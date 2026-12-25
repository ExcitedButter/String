# source this: headless EGL rendering for MuJoCo on this node (NVIDIA EGL libs unpacked by the String_World setup)
export LD_LIBRARY_PATH=/home/ubuntu/String_World/String_World_Solver/sys_gl/root/usr/lib/x86_64-linux-gnu:$LD_LIBRARY_PATH __EGL_VENDOR_LIBRARY_DIRS=/home/ubuntu/String_World/String_World_Solver/sys_gl/root/usr/share/glvnd/egl_vendor.d
export MUJOCO_GL=egl MUJOCO_EGL_DEVICE_ID=${MUJOCO_EGL_DEVICE_ID:-0} PYOPENGL_PLATFORM=egl
PY=/home/ubuntu/av_eval/tactile_mujoco/.venv/bin/python
export OMP_NUM_THREADS=4 OPENBLAS_NUM_THREADS=4 MKL_NUM_THREADS=4   # numpy on this 224-core node spends its time in thread overhead otherwise
