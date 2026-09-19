"""One logger for the whole backend. Every module calls get_logger(tag) and gets
a child of the same root, which writes to stderr AND to log.txt next to this
file - so a bad run leaves one file with the full timeline (env, rosbridge,
hardware commands, dashboard actions) instead of whatever scrolled off the
terminal. Match its timestamps against pi/log.txt to trace one button press
across the laptop -> Pi hop.

AVR_DEBUG=1 (default): DEBUG level (every trace). AVR_DEBUG=0: INFO only.
"""
import logging
import os
import sys
from pathlib import Path

LOG_PATH = Path(__file__).resolve().parent / "log.txt"

_root = logging.getLogger("avr")
_root.setLevel(logging.DEBUG if os.environ.get("AVR_DEBUG", "1") != "0" else logging.INFO)
if not _root.handlers:  # guard: main.py's submodules each import this once, but be safe
    fmt = logging.Formatter("%(asctime)s [%(name)s] %(message)s", "%H:%M:%S")
    for h in (logging.StreamHandler(sys.stderr), logging.FileHandler(LOG_PATH)):
        h.setFormatter(fmt)
        _root.addHandler(h)


def get_logger(tag):
    return _root.getChild(tag)
