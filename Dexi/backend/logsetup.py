"""One logger for the whole backend. Every module calls get_logger(tag) and gets
a child of the same root, which writes to stderr AND to log.txt next to this
file - so a bad run leaves one file with the full timeline (env, rosbridge,
dexi commands, dashboard actions) instead of whatever scrolled off the terminal.

The log level comes from config.py.
"""
import logging
import sys
from pathlib import Path

from config import DEBUG_LOGGING

LOG_PATH = Path(__file__).resolve().parent / "log.txt"

_root = logging.getLogger("dexi")
_root.setLevel(logging.DEBUG if DEBUG_LOGGING else logging.INFO)
if not _root.handlers:  # guard: main.py's submodules each import this once, but be safe
    # the file spans days and sub-second ordering matters (Nov 2: an undated line from another
    # day passed for a live event) - date + ms there, short time on the terminal
    for h, fmt in ((logging.StreamHandler(sys.stderr), logging.Formatter("%(asctime)s [%(name)s] %(message)s", "%H:%M:%S")),
                   (logging.FileHandler(LOG_PATH), logging.Formatter("%(asctime)s.%(msecs)03d [%(name)s] %(message)s", "%Y-%m-%d %H:%M:%S"))):
        h.setFormatter(fmt)
        _root.addHandler(h)


def get_logger(tag):
    return _root.getChild(tag)
