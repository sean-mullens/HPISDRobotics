"""One logger for the whole Pi agent. Every module calls get_logger(tag) and gets
a child of the same root, which writes to stderr (-> journalctl -u dexi-agent)
AND to log.txt next to this file - so a "nothing works on the AVR" report can be
matched against the laptop's backend/log.txt by timestamp.

DEXI_DEBUG=1 (default): DEBUG level (every _dbg trace). DEXI_DEBUG=0: INFO only.
"""
import logging
import os
import sys
from pathlib import Path

LOG_PATH = Path(__file__).resolve().parent / "log.txt"

_root = logging.getLogger("dexi")
_root.setLevel(logging.DEBUG if os.environ.get("DEXI_DEBUG", "1") != "0" else logging.INFO)
if not _root.handlers:
    fmt = logging.Formatter("%(asctime)s [%(name)s] %(message)s", "%H:%M:%S")
    for h in (logging.StreamHandler(sys.stderr), logging.FileHandler(LOG_PATH)):
        h.setFormatter(fmt)
        _root.addHandler(h)


def get_logger(tag):
    return _root.getChild(tag)
