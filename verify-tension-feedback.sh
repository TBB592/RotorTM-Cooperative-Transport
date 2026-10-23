#!/bin/bash
set -e
source "$(dirname -- "${BASH_SOURCE[0]}")/rotortm-env.sh"
roslaunch -p 11321 rotor_tm editable_launch.launch ground_start:=false gui:=false tension_feedback:=false >/tmp/rotortm-feedback-off.log 2>&1 &
scene=$!
trap 'kill -INT "$scene" 2>/dev/null || true' EXIT
python ${ROTORTM_PROJECT_ROOT}/tension_feedback_experiment.py off
kill -INT "$scene"
wait "$scene" || true
roslaunch -p 11321 rotor_tm editable_launch.launch ground_start:=false gui:=false tension_feedback:=true >/tmp/rotortm-feedback-on.log 2>&1 &
scene=$!
python ${ROTORTM_PROJECT_ROOT}/tension_feedback_experiment.py on
# Keep the verified feedback scene open for the user.
trap - EXIT
wait "$scene"