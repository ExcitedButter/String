#!/usr/bin/env bash
# Optional inspection views for an existing dribble run.
set -eo pipefail
source "$(dirname "${BASH_SOURCE[0]}")/../../../String_World/env.sh"
name=${1:-bb}
gpu=${2:-${CUDA_VISIBLE_DEVICES:-0}}
for az in 120 180 240; do
    "$SW_PY" "$SW_REPO/Rendering/harness/audio/scenes/basketball_view.py" "$name" "$az" "$gpu"
done
