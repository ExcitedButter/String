# Source from any task shell script:  source "$(dirname "${BASH_SOURCE[0]}")/../common/env.sh"
# Same variables and defaults as common/swpaths.py.
_BT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
source "$_BT/../../String_World_Solver/extensions_env.sh"
export SW_SPRING_SRC="${SW_SPRING_SRC:-$SW_OUT/fem_spring/src}"
export SW_CS_RUN_SPRING="${SW_CS_RUN_SPRING:-$SW_SPRING_SRC/build/release/cs_run}"
unset _BT
