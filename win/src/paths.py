"""Keep mutable data outside the frozen resource directory."""
from pathlib import Path
import sys

VERSION = '2.2.0'
ROOT = Path(sys.executable).resolve().parent if getattr(sys, 'frozen', False) else Path(__file__).resolve().parents[2]
RESOURCES = Path(getattr(sys, '_MEIPASS', ROOT))
LOGS = ROOT / 'logs'
RECORDINGS = ROOT / 'recordings'
CONTROL = LOGS / 'runtime' / 'control.json'
