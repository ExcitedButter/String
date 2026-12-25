# Source this from any directory; use the active environment or set SW_PY.
source "$(dirname "${BASH_SOURCE[0]}")/../../../String_World_Solver/extensions_env.sh"
export MUJOCO_GL=egl MUJOCO_EGL_DEVICE_ID=${MUJOCO_EGL_DEVICE_ID:-0} PYOPENGL_PLATFORM=egl
export PY="$SW_PY"
export OMP_NUM_THREADS=4 OPENBLAS_NUM_THREADS=4 MKL_NUM_THREADS=4   # numpy on this 224-core node spends its time in thread overhead otherwise
