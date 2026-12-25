"""Robot workflows and physical evidence tools for STRING."""
from pathlib import Path
import sys

__version__ = "0.1.0"

# Direct launches from String_Agent also need the sibling solver and rendering packages.
_checkout = Path(__file__).resolve().parents[2]
if (_checkout / "String_World/harness").is_dir() and str(_checkout) not in sys.path:
    sys.path.insert(0, str(_checkout))
