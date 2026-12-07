"""Search for AUV layouts where the camera misses any sampled point on the cable."""

import argparse
import csv
from datetime import datetime
import math
from pathlib import Path
import random
import sys
from tempfile import mkdtemp

LAYOUT_PARAMS = ("auvX", "auvY", "auvYaw", "cableStartY", "cableStartYaw", "cableBend",
                 "cablePeakFraction")
RETRYABLE_GAZEBO_TIMEOUT_EXIT = 75
TRIAL_FIELDS = ("trial", "requestedTrials", "seed", "missionTime", *LAYOUT_PARAMS,
                "coveragePercent", "verdict", "inspectionState", "framesChecked")


def main():
    import numpy as np
    from dotmap import DotMap
    from scenic.simulators.gazebo.sensors import GazeboCameraStartupTimeout
    from scenic.simulators.gazebo.utils.ros_services import GazeboServiceTimeout
    from verifai import Falsifier, ScenicSampler

    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--trials", type=int, default=2)
    parser.add_argument("--mission-time", type=float, help="time limit per trial in simulated seconds")
    parser.add_argument("--follow-speed", type=float, help="override cable following speed in m/s")
    parser.add_argument("--seed", type=int, help="seed for the sequence of sampled layouts")
    parser.add_argument("--results-dir", type=Path, default=Path("results"),
                        help="parent directory for batch results")
    args = parser.parse_args()
    if args.trials < 1:
        parser.error("--trials must be positive")
    params = {"autonomous": 1, "stopOnFullCoverage": 1}
    if args.follow_speed is not None:
        if not (math.isfinite(args.follow_speed) and args.follow_speed > 0):
            parser.error("--follow-speed must be finite and positive")
        params["followSpeed"] = args.follow_speed
    if args.mission_time is not None:
        if not math.isfinite(args.mission_time) or args.mission_time <= 0:
            parser.error("--mission-time must be finite and positive")
        params["missionTime"] = args.mission_time
    if args.seed is not None:
        # Seed both generators before sampler construction so a restarted
        # worker can replay its layout sequence from the first trial.
        random.seed(args.seed)
        np.random.seed(args.seed % 2**32)

    path = Path(__file__).with_name("setup_scene.scenic")
    sampler = ScenicSampler.fromScenario(str(path), params=params)
    args.results_dir.mkdir(parents=True, exist_ok=True)
    batch = Path(mkdtemp(prefix=datetime.now().strftime("%Y%m%d-%H%M%S-"),
                         dir=args.results_dir)).resolve()
    print(f"Running {args.trials} VerifAI trials. Results: {batch}", flush=True)
    with (batch / "trials.csv").open("w", newline="") as stream:
        writer = csv.writer(stream)
        writer.writerow(TRIAL_FIELDS)
        stream.flush()
        trial = 0

        def coverage_objective(simulation):
            # This callback runs after a completed simulation. A startup or
            # service exception produces no verdict row for the interrupted trial.
            nonlocal trial
            trial += 1
            records = simulation.result.records
            coverage = records["cableCoverage"]
            percent = coverage["percent"]
            passed = coverage["passed"]
            verdict = "pass" if passed else "counterexample"
            params = simulation.scene.params
            layout = {name: params[name] for name in LAYOUT_PARAMS}
            writer.writerow((trial, args.trials, args.seed, params["missionTime"], *layout.values(),
                             percent, verdict, records["inspectionState"], coverage["framesChecked"]))
            stream.flush()
            # The worker log and CSV expose each verdict while the batch runs.
            print(f"Trial {trial}/{args.trials}: {percent:g}% cable coverage — {verdict}", flush=True)
            if not passed:
                print("Layout:", layout, flush=True)
            return passed

        falsifier = Falsifier(sampler=sampler, monitor=coverage_objective,
                              falsifier_params=DotMap(n_iters=args.trials))
        try:
            falsifier.run_falsifier()
            errors = falsifier.error_table.table
            errors.to_csv(batch / "counterexamples.csv", index=False)
            falsifier.safe_table.table.to_csv(batch / "passes.csv", index=False)
            print(f"{len(errors)} counterexamples in {len(falsifier.samples)} trials. Results: {batch}")
        except (GazeboCameraStartupTimeout, GazeboServiceTimeout) as exc:
            if isinstance(exc, GazeboServiceTimeout) and exc.service not in (
                "/gzserver/reset_simulation", "/gzserver/set_simulation_state"
            ):
                raise
            print(str(exc), file=sys.stderr, flush=True)
            return RETRYABLE_GAZEBO_TIMEOUT_EXIT
        finally:
            falsifier.server.simulator.destroy()


if __name__ == "__main__":
    raise SystemExit(main())
