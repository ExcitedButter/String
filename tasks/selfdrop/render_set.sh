#!/bin/bash
set -eo pipefail
source "$(dirname "${BASH_SOURCE[0]}")/../../String_World/extensions_env.sh"
exec "$SW_PY" "$SW_REPO/Rendering/audio/paired_views.py" selfdrop --robot
