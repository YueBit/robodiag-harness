"""Exercise this checkout rather than any installed RoboDiag release."""
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "src"))
