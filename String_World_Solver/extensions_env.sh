# Source this file to use integrated tasks from any checkout location.
_sw_solver_dir="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
export SW_REPO="$(dirname "$_sw_solver_dir")"
export SW_SOLVER="${SW_SOLVER:-$_sw_solver_dir}"
export SW_FEM="${STRING_WORLD_FEM:-$SW_SOLVER/FEM}"
export SW_OUT="${SW_OUT:-$(dirname "$SW_REPO")/String_World_runs}"
export SW_FEM_OUTPUT="${SW_FEM_OUTPUT:-$SW_OUT/fem}"
export SW_AUDIO="$SW_REPO/Objects/audio_signal"
export SW_AUDIO_OUT="$SW_OUT/audio_signal"
export SW_TACTILE_FEM="$SW_REPO/Objects/tactile/fem"
export SW_TACTILE_MUJOCO="$SW_REPO/Objects/tactile/mujoco"
export SW_BT="$SW_REPO/Objects/bimanual"
export SW_RENDERING="$SW_REPO/Rendering/bimanual"
export SW_CS_RUN="${SW_CS_RUN:-$SW_FEM/build/release/cs_run}"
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
