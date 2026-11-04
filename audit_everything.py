#!/usr/bin/env python3
"""Read-only digital audit for DEXI.

Run from the repository root:
    python3 audit_everything.py

It never opens a network connection or starts the dashboard. The output is a
timestamped Markdown report under reports/ unless an output path is supplied.
"""
import datetime as dt
import platform
import shutil
import subprocess
import sys
from pathlib import Path


ROOT = Path(__file__).resolve().parent
REPORTS = ROOT / "reports"
VENV_PYTHON = ROOT / "Dexi" / ".venv" / "bin" / "python"
PYTHON = VENV_PYTHON if VENV_PYTHON.exists() else Path(sys.executable)
SOURCE_DIRS = ("Dexi/backend", "Dexi/pi")
TESTS = (
    ("DEXI offline controller suite", [str(PYTHON), "Dexi/backend/test_dexi.py", "--offline"]),
    ("DEXI Pi suite", [str(PYTHON), "Dexi/pi/test_pi.py"]),
)
SHELL_SCRIPTS = ("Dexi/install.sh", "Dexi/setup.sh", "Dexi/update.sh")
SAFETY_CHECKS = (
    ("DEXI flight defaults disabled", "Dexi/config.py", 'ENABLE_PX4 = False'),
    ("DEXI dashboard actions localhost-only", "Dexi/backend/dashboard.py", 'request.remote_addr not in {"127.0.0.1", "::1"}'),
    ("Route reset is blocked in active control", "Dexi/backend/flows/px4_raw_offboard.py", "route reset refused while flight control is active"),
    ("Physical acceptance checklist exists", "todo.md", "DEXI physical acceptance checklist"),
)


def run(command, timeout=120):
    """Run only local commands, retaining output even when a check fails."""
    try:
        done = subprocess.run(command, cwd=ROOT, text=True, stdout=subprocess.PIPE,
                              stderr=subprocess.STDOUT, timeout=timeout, check=False)
        return done.returncode, done.stdout.strip()
    except subprocess.TimeoutExpired as exc:
        return 124, (exc.stdout or "").strip() + "\nTIMED OUT"
    except Exception as exc:
        return 125, f"{type(exc).__name__}: {exc}"


def clipped(text, limit=12000):
    if len(text) <= limit:
        return text or "(no output)"
    return text[:limit] + f"\n… clipped {len(text) - limit} characters"


def status(code):
    return "PASS" if code == 0 else "FAIL"


def fenced(text):
    return "```text\n" + clipped(text) + "\n```"


def main():
    stamp = dt.datetime.now().astimezone()
    output = Path(sys.argv[1]).expanduser() if len(sys.argv) > 1 else REPORTS / f"digital-audit-{stamp:%Y%m%d-%H%M%S}.md"
    output = output if output.is_absolute() else ROOT / output
    output.parent.mkdir(parents=True, exist_ok=True)

    report = [
        "# DEXI digital audit",
        "",
        f"Generated: `{stamp.isoformat(timespec='seconds')}`",
        "",
        "Scope: local static checks and offline test suites only. This report does **not** prove PX4 SITL, DDS, rosbridge, camera, Pi hardware, RC, or aircraft behavior.",
        "",
        "## Environment",
        "",
        f"- DEXI directory: `{ROOT / 'Dexi'}`",
        f"- Python: `{PYTHON}`",
        f"- Platform: `{platform.platform()}`",
        f"- Git available: `{bool(shutil.which('git'))}`",
        "",
    ]

    code, text = run(["git", "status", "--short", "--", "Dexi", "audit_everything.py", "todo.md"])
    report += ["## DEXI working tree", "", f"Result: **{status(code)}**", "", fenced(text), ""]

    py_files = [path for directory in SOURCE_DIRS for path in (ROOT / directory).rglob("*.py")]
    report += ["## Inventory", "", f"- Python source files checked: `{len(py_files)}`", f"- Shell scripts checked: `{len(SHELL_SCRIPTS)}`", ""]

    compile_command = [str(PYTHON), "-m", "compileall", "-q", *SOURCE_DIRS]
    code, text = run(compile_command)
    report += ["## Python compilation", "", f"Result: **{status(code)}**", "", fenced(text), ""]

    shell_command = ["bash", "-n", *SHELL_SCRIPTS]
    code, text = run(shell_command)
    report += ["## Shell syntax", "", f"Result: **{status(code)}**", "", fenced(text), ""]

    report += ["## Safety/static contracts", ""]
    for label, relative, needle in SAFETY_CHECKS:
        path = ROOT / relative
        found = path.is_file() and needle in path.read_text(errors="replace")
        report.append(f"- **{'PASS' if found else 'FAIL'}** — {label} (`{relative}`)")
    report.append("")

    report += ["## Offline test suites", ""]
    passed = 0
    for label, command in TESTS:
        code, text = run(command)
        passed += code == 0
        report += [f"### {label}", "", f"Command: `{' '.join(command)}`", "", f"Result: **{status(code)}**", "", fenced(text), ""]

    code, text = run(["git", "diff", "--check"])
    report += ["## Patch whitespace", "", f"Result: **{status(code)}**", "", fenced(text), ""]
    report += ["## Result", "", f"Offline suites passed: **{passed}/{len(TESTS)}**.", "",
               "A passing report is a prerequisite only. Continue with the physical gates in [`todo.md`](../todo.md) before enabling flight.", ""]
    output.write_text("\n".join(report))
    print(output)
    return 0 if passed == len(TESTS) else 1


if __name__ == "__main__":
    raise SystemExit(main())
