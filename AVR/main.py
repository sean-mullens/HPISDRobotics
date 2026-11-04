#!/usr/bin/env python3
"""Start the AVR (DEXI-10) dashboard. Run from anywhere with: python3 AVR/main.py"""
import os
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parent
VENV_PYTHON = ROOT / ".venv" / "bin" / "python"

if VENV_PYTHON.exists() and Path(sys.prefix).resolve() != (ROOT / ".venv").resolve():
    os.execv(VENV_PYTHON, [str(VENV_PYTHON), str(__file__)])

sys.path.insert(0, str(ROOT / "backend"))

from backend.main import main  # noqa: E402


if __name__ == "__main__":
    main()
