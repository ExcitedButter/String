"""Solver experiments use the same file receipts and finite runner as robot trials."""
from pathlib import Path
import sys

_agent = Path(__file__).resolve().parents[2] / "String_Agent"
if (_agent / "harness/io.py").is_file() and str(_agent) not in sys.path:
    sys.path.insert(0, str(_agent))
