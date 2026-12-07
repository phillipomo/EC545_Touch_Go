"""Make the existing project code importable from tag_nav/ (reused, not copied)."""
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parent.parent
for p in (ROOT, ROOT / "conttroller_test", ROOT / "flight_con", ROOT / "tag_nav" / "drone", ROOT / "tag_nav"):
    if str(p) not in sys.path:
        sys.path.append(str(p))
