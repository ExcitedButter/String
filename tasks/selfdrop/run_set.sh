#!/bin/bash
set -eo pipefail
source "$(dirname "${BASH_SOURCE[0]}")/../audio.sh"
run_drop_cases under 2 "$@"
