#!/usr/bin/env bash
set -euo pipefail
if [[ $# -lt 2 ]]; then
  echo 'Usage: bash ../String_World/harness/adapters/build_al_contact.sh CLEAN_SOLVER_CHECKOUT EXTERNAL_BUILD_DIR [CMAKE_OPTIONS...]' >&2
  exit 2
fi
h4d_root="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.." && pwd)"
al_source="$(realpath -- "$1")"
al_build="$(realpath -m -- "$2")"
shift 2
case "$al_build/" in "$h4d_root/"*) echo 'Build outside the harness source tree' >&2; exit 2;; esac
if [[ -n "$(git -C "$al_source" status --porcelain)" ]]; then
  echo 'Use a clean, version-pinned solver checkout; do not build active drafts' >&2
  exit 2
fi
al_revision="$(git -C "$al_source" rev-parse HEAD)"
al_compile_source="$al_build/source"
al_compat="$h4d_root/adapters/al_contact_build/gcc_compat.patch"
al_telemetry="$h4d_root/adapters/al_contact_build/telemetry.patch"
if [[ ! -d "$al_compile_source/.git" ]]; then
  mkdir -p "$al_build"
  git clone --shared --no-checkout "$al_source" "$al_compile_source"
  git -C "$al_compile_source" checkout --detach "$al_revision"
  git -C "$al_compile_source" apply --unidiff-zero "$al_compat"
  git -C "$al_compile_source" apply "$al_telemetry"
else
  if [[ "$(git -C "$al_compile_source" rev-parse HEAD)" != "$al_revision" ]] || \
     [[ -n "$(git -C "$al_compile_source" ls-files --others --exclude-standard)" ]]; then
    echo 'Build source identity changed; use a new build directory' >&2; exit 2
  fi
  git -C "$al_compile_source" apply --unidiff-zero --reverse --check "$al_compat"
  git -C "$al_compile_source" apply --reverse --check "$al_telemetry"
fi
"${H4D_PYTHON:-python3}" - "$al_compile_source" "$al_compat" "$al_telemetry" <<'PY'
import pathlib, re, subprocess, sys, tempfile
source=pathlib.Path(sys.argv[1]); patches=[pathlib.Path(x) for x in sys.argv[2:]]
paths={p for patch in patches for p in re.findall(r'^\+\+\+ b/(.+)$',patch.read_text(),re.M)}
changed=set(subprocess.check_output(['git','-C',str(source),'diff','--name-only'],text=True).splitlines())
if changed != paths: raise SystemExit('Build source has undeclared edits')
with tempfile.TemporaryDirectory(dir=source.parent,prefix='patch-check-') as directory:
    base=pathlib.Path(directory)
    for relative in paths:
        target=base/relative; target.parent.mkdir(parents=True,exist_ok=True)
        target.write_bytes(subprocess.check_output(['git','-C',str(source),'show','HEAD:'+relative]))
    for patch in patches:
        subprocess.run(['git','apply','--unidiff-zero',str(patch)],cwd=base,check=True)
    if any((source/p).read_bytes() != (base/p).read_bytes() for p in paths):
        raise SystemExit('Build source differs from the declared compatibility/observation patches')
PY
cmake -S "$al_compile_source" -B "$al_build/cmake" \
  -DCMAKE_BUILD_TYPE=Release -DCS_USE_DOUBLE=ON -DCS_ENABLE_GUI=OFF \
  -DCMAKE_PROJECT_contact_solver_INCLUDE="$h4d_root/adapters/al_contact_build/describe.cmake" \
  "$@"
cmake --build "$al_build/cmake" --target cs_run h4d_al_describe --parallel "${H4D_BUILD_JOBS:-4}"
"${H4D_PYTHON:-python3}" - "$al_build" "$al_revision" "$al_compat" "$al_telemetry" "$h4d_root/adapters/al_contact_build" <<'PY'
import hashlib, json, pathlib, sys
root=pathlib.Path(sys.argv[1])
def sha(path): return hashlib.sha256(path.read_bytes()).hexdigest()
value={'solver_revision':sys.argv[2], 'compatibility_patch_sha256':sha(pathlib.Path(sys.argv[3])),
       'telemetry_patch_sha256':sha(pathlib.Path(sys.argv[4])),
       'telemetry_sources':{name:sha(pathlib.Path(sys.argv[5])/name) for name in ('telemetry.inc','telemetry_config.h')},
       'solver_sha256':sha(root/'cmake/cs_run'), 'describe_sha256':sha(root/'cmake/h4d_al_describe')}
(root/'build_manifest.json').write_text(json.dumps(value,indent=2)+'\n')
print(json.dumps(value))
PY
