# Source this file to use integrated tasks from any checkout location.
_sw_solver_dir="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
export SW_REPO="$(dirname "$_sw_solver_dir")"
export SW_SOLVER="${SW_SOLVER:-$_sw_solver_dir}"
export SW_FEM="${STRING_WORLD_FEM:-$SW_SOLVER/solvers/FEM}"
export SW_OUT="${SW_OUT:-$(dirname "$SW_REPO")/String_World_runs}"
export SW_FEM_OUTPUT="${SW_FEM_OUTPUT:-$SW_OUT/fem}"
export SW_AUDIO="$SW_REPO/tasks/daily_life"
export SW_AUDIO_OUT="$SW_OUT"
export SW_TACTILE_FEM="$SW_REPO/tasks/daily_life/harp/tactile"
export SW_TACTILE_MUJOCO="$SW_REPO/Rendering/harness/tactile"
export SW_BT="$SW_REPO/tasks/daily_life/tactile"
export SW_RENDERING="$SW_REPO/Rendering/harness/bimanual"
_sw_build="$SW_OUT/build/fem"
_sw_stock="$_sw_build/stock/build/release/cs_run"
if [[ ! -x "$_sw_stock" ]]; then _sw_stock="$SW_FEM/build/release/cs_run"; fi
export SW_CS_RUN="${SW_CS_RUN:-$_sw_stock}"
export SW_SPRING_SRC="${SW_SPRING_SRC:-$_sw_build/spring}"
export SW_CS_RUN_SPRING="${SW_CS_RUN_SPRING:-$SW_SPRING_SRC/build/release/cs_run}"
export SW_CS_RUN_PATCHED="${SW_CS_RUN_PATCHED:-$_sw_build/buckle/build/release/cs_run}"
export SW_CS_RUN_CKPT="${SW_CS_RUN_CKPT:-$_sw_build/checkpoint/build/release/cs_run}"
unset _sw_stock _sw_build
export SW_SHARPA_WAVE="${SW_SHARPA_WAVE:-$SW_OUT/dependencies/sharpa-urdf-usd-xml/wave_01}"
export PYTHONPATH="$SW_REPO${PYTHONPATH:+:$PYTHONPATH}"
if [[ -z "${SW_PY:-}" ]]; then
    if [[ -x "$SW_SOLVER/env/bin/python" ]]; then
        export SW_PY="$SW_SOLVER/env/bin/python"
    else
        export SW_PY="$(command -v python3)"
    fi
fi
export PATH="$(dirname "$SW_PY"):$PATH"
unset _sw_solver_dir
