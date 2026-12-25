# source ~/String_World/env.sh : the one environment of FEM and MPM (~/String_World/env).
# It holds the CUDA 13.0 toolkit + ninja (to build FEM) and the Python packages of both projects.
# No GPU is selected here; export CUDA_DEVICE_ORDER / CUDA_VISIBLE_DEVICES yourself.
source /home/zhicao/miniconda3/etc/profile.d/conda.sh
conda activate /home/zhicao/String_World/env
# build FEM with the system gcc 13 (the env's own gcc 14 uses a sysroot without zlib)
unset NVCC_PREPEND_FLAGS CONDA_BUILD_SYSROOT CMAKE_ARGS CFLAGS CXXFLAGS CPPFLAGS LDFLAGS DEBUG_CFLAGS DEBUG_CXXFLAGS DEBUG_CPPFLAGS
export CC=/usr/bin/gcc CXX=/usr/bin/g++ CUDAHOSTCXX=/usr/bin/g++
export CMAKE_PREFIX_PATH=$CONDA_PREFIX
