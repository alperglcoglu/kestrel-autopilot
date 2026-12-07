import sys
from pathlib import Path

# Temporary: lets the regression test import the prototype from the repo root.
sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
