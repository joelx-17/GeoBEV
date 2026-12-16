import sys
from pathlib import Path

# Locate the project root (the directory containing this file)
PROJECT_ROOT = Path(__file__).resolve().parent

# Add src to Python's import search path
SRC_DIR = PROJECT_ROOT / "src"
DATA_DIR = PROJECT_ROOT / "data"

if str(SRC_DIR) not in sys.path:
    sys.path.insert(0, str(SRC_DIR))


def get_project_path(*paths):
    """Return an absolute path relative to the project root."""
    return PROJECT_ROOT.joinpath(*paths)
