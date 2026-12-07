#!/usr/bin/env -S uv run --no-project python
"""Run independent VerifAI batches and compare their sampled layouts."""

import argparse
import csv
from datetime import datetime
import math
import os
from pathlib import Path
import signal
import subprocess
from tempfile import mkdtemp
import time

from falsify import LAYOUT_PARAMS, RETRYABLE_GAZEBO_TIMEOUT_EXIT, TRIAL_FIELDS


PROJECT = Path(__file__).resolve().parent


def run_workers(args, directory):
    # CPU affinity gives the logical cores Linux makes available to this
    # launcher. The queue can contain more seeded batches than active servers.
    limit = min(args.workers, len(os.sched_getaffinity(0)))
    print(f"Running up to {limit} Gazebo workers at once.", flush=True)
    # Let each run.sh reserve a free ROS domain and create its own partition.
    env = os.environ.copy()
    env.pop("ROS_DOMAIN_ID", None)
    env.pop("GZ_PARTITION", None)
    env.update(OPENBLAS_NUM_THREADS="1", OMP_NUM_THREADS="1", OPENCV_FOR_THREADS_NUM="1")
    processes = {}
    stopping = False

    def stop(signum, frame):
        nonlocal stopping
        stopping = True

    def launch(worker, output):
        output.mkdir()
        cmd = [PROJECT / "run.sh", "--falsify", "--trials", str(args.trials_per_worker),
               "--seed", str(args.seed + worker - 1), "--results-dir", output,
               "--follow-speed", str(args.follow_speed)]
        if args.mission_time is not None:
            cmd.extend(["--mission-time", str(args.mission_time)])
        with (output / "run.log").open("w") as log:
            try:
                return subprocess.Popen(cmd, env=env, stdout=log, stderr=subprocess.STDOUT,
                                        start_new_session=True)
            except OSError as exc:
                print(f"Could not launch worker {worker}: {exc}", file=log)
                return None

    retried = set()
    pending = {}
    next_worker = 1
    previous = {sig: signal.signal(sig, stop) for sig in (signal.SIGTERM, signal.SIGINT)}
    try:
        while (next_worker <= args.workers or pending) and not stopping:
            while next_worker <= args.workers and len(pending) < limit and not stopping:
                worker = next_worker
                next_worker += 1
                process = launch(worker, directory / f"worker-{worker:02}")
                if process is not None:
                    processes[worker] = pending[worker] = process
                # Spread ROS discovery and camera startup when filling free slots.
                if next_worker <= args.workers:
                    time.sleep(1.5)
            for worker, process in list(pending.items()):
                status = process.poll()
                if status is None:
                    continue
                if status == RETRYABLE_GAZEBO_TIMEOUT_EXIT and worker not in retried and not stopping:
                    # Reuse this slot and worker number so launch derives the
                    # original seed. Store the replay beside the first attempt.
                    retried.add(worker)
                    print(f"Worker {worker:02} hit a Gazebo timeout. Retrying once with a fresh server.",
                          flush=True)
                    retry = launch(worker, directory / f"worker-{worker:02}" / "retry")
                    if retry is not None:
                        processes[worker] = pending[worker] = retry
                        continue
                del pending[worker]
                print(f"Worker {worker:02} exited with status {status} "
                      f"({len(processes) - len(pending)}/{args.workers} workers collected)", flush=True)
            if pending:
                time.sleep(1)
    finally:
        # run.sh's EXIT trap shuts down its separate ROS/Gazebo server group.
        for process in processes.values():
            if process.poll() is None:
                try:
                    os.killpg(process.pid, signal.SIGTERM)
                except ProcessLookupError:
                    pass
        for process in processes.values():
            process.wait()
        for sig, handler in previous.items():
            signal.signal(sig, handler)
    return {worker: p.returncode for worker, p in processes.items()}


def read_attempt(folder, seed, count):
    files = list(folder.glob("*/trials.csv"))
    if len(files) != 1:
        raise ValueError(f"expected one trials.csv, found {len(files)}")
    with files[0].open(newline="") as stream:
        reader = csv.DictReader(stream)
        # Older experiments always placed the bend halfway along the cable.
        centered = reader.fieldnames == [f for f in TRIAL_FIELDS if f != "cablePeakFraction"]
        if not centered and reader.fieldnames != list(TRIAL_FIELDS):
            raise ValueError("unexpected CSV header")
        for trial, row in enumerate(reader, start=1):
            if centered:
                row["cablePeakFraction"] = "0.5"
            if None in row or None in row.values():
                raise ValueError(f"incomplete CSV row {reader.line_num}")
            if (int(row["trial"]) != trial or trial > count or int(row["seed"]) != seed
                    or int(row["requestedTrials"]) != count):
                raise ValueError(f"unexpected trial number, seed, or batch size at trial {trial}")
            layout = tuple(float(row[name]) for name in LAYOUT_PARAMS)
            if not all(map(math.isfinite, layout)) or row["verdict"] not in ("pass", "counterexample"):
                raise ValueError(f"invalid layout or verdict at trial {trial}")
            yield row, layout


def aggregate(args, directory, statuses):
    rows = []
    first_layout = {}
    issues = []
    passes = 0
    for worker in range(1, args.workers + 1):
        folder = directory / f"worker-{worker:02}"
        if statuses.get(worker) != 0:
            issues.append(f"{folder.name}: exit status {statuses.get(worker, 'not launched')}")
        accepted = []
        attempts = [folder]
        if (folder / "retry").exists():
            attempts.append(folder / "retry")
        for attempt in attempts:
            try:
                for index, (row, layout) in enumerate(read_attempt(
                        attempt, args.seed + worker - 1, args.trials_per_worker)):
                    # Replayed trials validate the seed sequence. Their first verdict stands.
                    if index < len(accepted):
                        if accepted[index][1] != layout:
                            raise ValueError(f"replayed layout differs at trial {index + 1}")
                    else:
                        accepted.append((row, layout))
            except (OSError, ValueError) as exc:
                issues.append(f"{attempt.relative_to(directory)}: {exc}")
                break
        for row, layout in accepted:
            # Coincident layouts from separate trials stay in the results.
            # duplicateOf identifies the earliest worker/trial for comparison.
            duplicate = first_layout.get(layout, "")
            first_layout.setdefault(layout, f"{worker}:{row['trial']}")
            rows.append({**row, "worker": worker, "duplicateOf": duplicate})
            passes += row["verdict"] == "pass"
        if len(accepted) != args.trials_per_worker:
            issues.append(f"{folder.name}: collected {len(accepted)}/{args.trials_per_worker} trials")

    output = directory / ("trials.partial.csv" if issues else "trials.csv")
    with output.open("w", newline="") as stream:
        writer = csv.DictWriter(stream, fieldnames=("worker", *TRIAL_FIELDS, "duplicateOf"))
        writer.writeheader()
        writer.writerows(rows)
    expected = args.workers * args.trials_per_worker
    summary = [f"Follow speed: {args.follow_speed:g} m/s.",
               f"Collected {len(rows)}/{expected} trials. {len(first_layout)} distinct layouts, "
               f"{len(rows) - len(first_layout)} repeat rows.", f"Combined results: {output}"]
    if issues:
        summary.extend(["Experiment incomplete. Check the worker logs.", *issues])
    else:
        summary.append(f"{passes} passes, {expected - passes} counterexamples "
                       f"({passes / expected:.1%} pass rate across all trials).")
    report = "\n".join(summary)
    (directory / "summary.txt").write_text(report + "\n")
    print(report, flush=True)
    if rows:
        # Use the simulation environment's Matplotlib even when the launcher uses system Python.
        subprocess.run(["uv", "run", "--no-project", "--python", PROJECT / ".venv/bin/python",
                        PROJECT / "plot_configurations.py", output], check=True)
    return 1 if issues else 0


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--workers", type=int, default=35,
                        help="number of seeded batches; concurrent workers are capped at available logical CPUs")
    parser.add_argument("--trials-per-worker", type=int, default=5)
    parser.add_argument("--follow-speed", type=float, default=0.10, help="cable following speed in m/s")
    parser.add_argument("--seed", type=int, default=233, help="seed for the first worker")
    parser.add_argument("--mission-time", type=float, help="simulated seconds per trial")
    parser.add_argument("--results-dir", type=Path, default=PROJECT / "results")
    args = parser.parse_args()
    if args.workers < 1 or args.trials_per_worker < 1:
        parser.error("worker and trial counts must be positive")
    if not (math.isfinite(args.follow_speed) and args.follow_speed > 0):
        parser.error("--follow-speed must be finite and positive")
    if args.mission_time is not None and not (math.isfinite(args.mission_time) and args.mission_time > 0):
        parser.error("--mission-time must be finite and positive")
    if not (PROJECT / ".venv/bin/scenic").is_file():
        parser.error("set up the repository's .venv using the instructions in README.md")
    args.results_dir.mkdir(parents=True, exist_ok=True)
    directory = Path(mkdtemp(prefix=datetime.now().strftime("parallel-%Y%m%d-%H%M%S-"),
                             dir=args.results_dir)).resolve()
    print(f"Starting {args.workers} Gazebo workers × {args.trials_per_worker} trials "
          f"at {args.follow_speed:g} m/s. "
          f"Worker seeds {args.seed}–{args.seed + args.workers - 1}.\nResults: {directory}", flush=True)
    statuses = run_workers(args, directory)
    return aggregate(args, directory, statuses)


if __name__ == "__main__":
    raise SystemExit(main())
