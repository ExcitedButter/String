#!/usr/bin/env bash
# Headless entry: pass the user goal through without retrieving task history.
set -euo pipefail

usage() {
  printf '%s\n' 'Usage: bash scripts/start_codex.sh TASK_DIRECTORY --prompt TEXT [-- CODEX_EXEC_FLAGS...]' >&2
}

if [[ $# -lt 1 ]]; then
  usage
  exit 2
fi
h4d_task_arg="$1"
shift
h4d_goal=''
h4d_flags=()
while [[ $# -gt 0 ]]; do
  case "$1" in
    --prompt)
      if [[ $# -lt 2 ]]; then usage; exit 2; fi
      h4d_goal="$2"
      shift 2
      ;;
    --)
      shift
      h4d_flags=("$@")
      break
      ;;
    *) usage; exit 2 ;;
  esac
done
if [[ -z "$h4d_goal" || ! -d "$h4d_task_arg" ]]; then
  usage
  exit 2
fi
h4d_task="$(cd -- "$h4d_task_arg" && pwd -P)"

# No model, permission, scheduler or delegation defaults. Keep the real CLI's
# exit status and signals; H4D_CODEX may name an existing executable wrapper.
exec "${H4D_CODEX:-codex}" exec --cd "$h4d_task" "${h4d_flags[@]}" - <<< "$h4d_goal"
