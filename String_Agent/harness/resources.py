"""Find shared agent resources in a checkout or a regular wheel installation."""
from pathlib import Path
import sysconfig

ROOT = Path(__file__).resolve().parents[1]
if not (ROOT / "harness/config/capabilities.json").is_file():
    ROOT = Path(sysconfig.get_path("data")) / "share/string-world"
CONFIG = ROOT / "harness/config"
