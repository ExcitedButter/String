#!/bin/bash
set -eu
umask 077
HERE="$(cd "$(dirname "$0")" && pwd)"
exec "$HERE/environment/python-env/bin/python" -I -B "$HERE/actions/left_agent/agentic.py" simulate
