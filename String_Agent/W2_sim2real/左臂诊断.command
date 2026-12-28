#!/bin/bash
set -eu
umask 077
HERE="$(cd "$(dirname "$0")" && pwd)"
exec "$HERE/environment/python-env/bin/python" -I -B "$HERE/real_robot/left_diagnostics.py"
