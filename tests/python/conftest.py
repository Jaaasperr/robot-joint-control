import sys
from pathlib import Path

# Make `python_sim` importable when pytest is run from the repo root.
sys.path.insert(0, str(Path(__file__).resolve().parents[2]))
