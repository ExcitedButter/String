#!/bin/bash
# Find the repository without a machine-specific checkout path.
_sw_checkout="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
while [[ ! -f "$_sw_checkout/String_World/env.sh" && "$_sw_checkout" != / ]]; do _sw_checkout="$(dirname "$_sw_checkout")"; done
source "$_sw_checkout/String_World/env.sh"
unset _sw_checkout
mkdir -p "$SW_AUDIO_OUT/harp/console" "$SW_FEM_OUTPUT"
# start.sh [GPU] : (re)start the String_World console on 127.0.0.1:8791
cd "$SW_REPO/Rendering/harness/audio/harp_console" || exit 1
source "$SW_SOLVER/env.sh"
setsid nohup "$SW_PY" server.py --port 8791 --gpu "${1:-0}" > "$SW_AUDIO_OUT/harp/console/server.log" 2>&1 &
