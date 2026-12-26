#!/bin/bash
set -eo pipefail
source "$(dirname "${BASH_SOURCE[0]}")/../../../String_World/harness/fem/audio.sh"
run_drop_cases under "$@"
