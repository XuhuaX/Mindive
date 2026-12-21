#!/usr/bin/env bash
set -euo pipefail
here=$(cd "$(dirname "$0")" && pwd)
cd "${ROBODOJO_ROOT:?Set ROBODOJO_ROOT to your RoboDojo checkout}"
export PYTHONPATH="$PWD:$PWD/XPolicyLab${PYTHONPATH:+:$PYTHONPATH}"
export WEB_PORT=${WEB_PORT:-8791} BROWSER_PORT=${BROWSER_PORT:-8791} STICK_PORT=${STICK_PORT:-8793} EVAL_NUM=1
exec "${MINDIVE_PYTHON:-python}" -u "$here/gpu.py" --task_name stack_blocks --env_cfg_type route_x5 --device_id 0 \
    --policy_name web_console --port 9999 --additional_info mindive --seed 0 \
    --num_envs 1 --headless --enable_cameras \
    --kit_args="--enable isaacsim.replicator.behavior --enable isaacsim.sensors.camera"
