#!/usr/bin/env bash
set -euo pipefail
here="$(cd "$(dirname "$0")" && pwd)"
python_exe="${PYTHON_EXE:-python3}"
dest="${1:?specify an external build directory}"
mkdir -p "$dest"
suffix="$("$python_exe" -c 'import sysconfig; print(sysconfig.get_config_var("EXT_SUFFIX"))')"
include_flags="$("$python_exe" -c '
import pybind11, sysconfig
paths = (sysconfig.get_path("include"), sysconfig.get_path("platinclude"), pybind11.get_include())
for path in dict.fromkeys(paths):
    print("-I" + path)
')"
mapfile -t flags <<< "$include_flags"
target="$dest/filament_contact$suffix"
if [[ "${FILAMENT_MOVING_SURFACES:-0}" == 1 ]]; then
    flags+=("-DFILAMENT_MOVING_SURFACES")
fi
"${CXX:-c++}" -o "$target.$$" -std=c++17 -Wall -Wextra -O3 -ffp-contract=off -fvisibility=hidden -fPIC -shared -DNDEBUG -DEIGEN_DONT_PARALLELIZE -I"${EIGEN:-/usr/include/eigen3}" "$here/bind.cpp" "${flags[@]}"
mv "$target.$$" "$target"
echo "$target"
