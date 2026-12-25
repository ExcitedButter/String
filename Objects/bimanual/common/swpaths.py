"""Paths shared by every task in Objects/bimanual.

Code lives in this repository; simulation outputs do not (repository rule: research outputs live outside it).
Runtime locations can be overridden by environment variables; code follows the checkout:

  SW_SOLVER        String_World_Solver checkout with its built env           default <repo>/String_World_Solver
  STRING_WORLD_FEM optional FEM source/build override                        default $SW_SOLVER/FEM
  SW_PY            Python of the task env                                    solver env if present, else active Python
  SW_CS_RUN        stock FEM solver binary                                   default $SW_SOLVER/FEM/build/release/cs_run
  SW_CS_RUN_SPRING FEM solver built with solver_patches/springs.diff         default $SW_SPRING_SRC/build/release/cs_run
  SW_SPRING_SRC    source tree of that spring build (the solver's cwd)       default $SW_OUT/fem_spring/src
  SW_OUT           root of all run outputs; task <t> writes to $SW_OUT/<t>   default <repo>/../String_World_runs

Usage in a task script:
    import os, sys
    sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "common"))
    import swpaths as SP
    OUT = SP.out("onesheet")          # = $SW_OUT/onesheet, created if missing
"""
import os
import sys

BT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))          # .../Objects/bimanual
REPO = os.path.dirname(os.path.dirname(BT))
COMMON = os.path.join(BT, "common")
SOLVER = os.environ.get("SW_SOLVER", os.path.join(REPO, "String_World_Solver"))
FEM = os.environ.get("STRING_WORLD_FEM", os.path.join(SOLVER, "FEM"))
FEM_TOOL = os.path.join(FEM, "tool")
CS_RUN = os.environ.get("SW_CS_RUN", os.path.join(FEM, "build", "release", "cs_run"))
_solver_python = os.path.join(SOLVER, "env", "bin", "python")
PY = os.environ.get("SW_PY", _solver_python if os.access(_solver_python, os.X_OK) else sys.executable)
OUT_ROOT = os.environ.get("SW_OUT", os.path.join(os.path.dirname(REPO), "String_World_runs"))
SPRING_SRC = os.environ.get("SW_SPRING_SRC", os.path.join(OUT_ROOT, "fem_spring", "src"))
CS_RUN_SPRING = os.environ.get("SW_CS_RUN_SPRING", os.path.join(SPRING_SRC, "build", "release", "cs_run"))


def task_dir(name):
    """Code directory of a task in this repository."""
    return os.path.join(BT, name)


def out(name, *sub, make=True):
    """Output directory of a task: $SW_OUT/<name>/<sub...> (outside the repository)."""
    p = os.path.join(OUT_ROOT, name, *sub)
    if make:
        os.makedirs(p, exist_ok=True)
    return p
