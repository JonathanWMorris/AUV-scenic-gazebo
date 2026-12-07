#!/usr/bin/env bash
set -eo pipefail

number='^[+-]?([0-9]+([.][0-9]*)?|[.][0-9]+)$'
if [[ $# != 2 || ! $1 =~ $number || ! $2 =~ $number ]]; then
    echo "Usage: $0 LEFT_NEWTONS RIGHT_NEWTONS" >&2
    exit 2
fi

source /opt/ros/lyrical/setup.bash
# Use the partition printed by run.sh to reach that particular server.
export GZ_PARTITION="${GZ_PARTITION:-auv_manual}"

publish() {
    gz topic -t "/model/auv/joint/${1}_thruster/cmd_thrust" \
        -m gz.msgs.Double -p "data: ${2#+}"
}

# Start both publishers before waiting so one side needn't finish discovery
# before the other can send its force.
publish left "$1" &
left_pid=$!
publish right "$2" &
right_pid=$!
status=0
wait "$left_pid" || status=$?
wait "$right_pid" || status=$?
exit "$status"
