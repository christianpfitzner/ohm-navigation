#!/usr/bin/env python3
"""The tests of your STUDENT blocks, from any folder.

    python3 check.py 1.3                                   in the folder of the lab
    ros2 run ohm_navigation check.py 1.3                   anywhere, after colcon build

    check.py 1.3     the tests of block 1.3, with what went wrong
    check.py 1       every block of task 1: empty, fails or passes
    check.py         every block of the lab
    check.py --github    the same as a table for GitHub Actions; fails if a block you wrote fails
"""
import base64
import json
import os
import re
import subprocess
import sys
import tempfile
import xml.etree.ElementTree as ET
import zlib

PACKAGE = "ohm_navigation"
TESTS = os.path.join("test", "test_navigation.py")
EMPTY = re.compile(r'raise NotImplementedError\("STUDENT ([\dZ]+\.\d+)"\)')
PYTEST = [sys.executable, "-m", "pytest", "-q", "-p", "no:cacheprovider"]
ENV = dict(os.environ, PYTEST_DISABLE_PLUGIN_AUTOLOAD="1")   # a broken plugin in ~/.local stops pytest


def find_root() -> str:
    """The folder of the lab: next to this file (also via the symlink in install/), else in src/ of the workspace."""
    here = os.path.dirname(os.path.realpath(__file__))
    if os.path.exists(os.path.join(here, TESTS)):
        return here
    try:                                       # ros2 run without --symlink-install: install/<package> -> src/
        from ament_index_python.packages import get_package_prefix
        workspace = os.path.dirname(os.path.dirname(get_package_prefix(PACKAGE)))
        for folder, dirs, files in os.walk(os.path.join(workspace, "src")):
            depth = folder.count(os.sep) - workspace.count(os.sep)
            dirs[:] = [d for d in dirs if not d.startswith(".") and depth < 3]
            if "COLCON_IGNORE" in files:
                dirs[:] = []
            elif "package.xml" in files and os.path.exists(os.path.join(folder, TESTS)):
                with open(os.path.join(folder, "package.xml"), encoding="utf-8") as handle:
                    if f"<name>{PACKAGE}</name>" in handle.read():
                        return folder
    except Exception:
        pass
    sys.exit(f"The folder of the lab is not found. Run  python3 check.py  in the folder {PACKAGE}, or build it\n"
             f"(colcon build --symlink-install --packages-select {PACKAGE}) and source install/setup.bash.")


def keys_of(name: str) -> list:
    """What a test checks, from its name: test_task1_3_... ['1.3'], test_task2_2_and_2_3_... ['2.2', '2.3'],
    test_task1_all_... or test_stage1_... ['task 1'] (the blocks of task 1 together), test_extra_... ['task Z']."""
    match = re.match(r"test_(?:task|stage)(\d+)(?:_(.*))?$", name)
    if match:
        task, rest = match[1], match[2] or ""
        numbers = re.match(r"(\d+)(?:_and_(\d+)_(\d+))?(?:_|$)", rest)
        if numbers:
            return [f"{task}.{numbers[1]}"] + ([f"{numbers[2]}.{numbers[3]}"] if numbers[2] else [])
        return [f"task {task}"]
    match = re.match(r"test_extra(?:_Z?(\d+)(?:_|$))?", name)
    if match:
        return [f"Z.{match[1]}"] if match[1] else ["task Z"]
    return []


def task_of(key: str) -> str:
    return key.replace("task ", "").split(".")[0]


def label(key: str) -> str:
    return "extra" if key == "task Z" else key


def empty_blocks(root: str) -> dict:
    """{block: 'file:line'} of every block that still has its raise NotImplementedError."""
    found = {}
    folder = os.path.join(root, "student")
    for name in sorted(os.listdir(folder)):
        if name.endswith(".py"):
            with open(os.path.join(folder, name), encoding="utf-8") as handle:
                for number, line in enumerate(handle, 1):
                    match = EMPTY.search(line)
                    if match:
                        found[match[1]] = f"student/{name}:{number}"
    return found


def all_blocks(root: str) -> list:
    """Every block of the lab, from the hints (PACKAGE/hints.dat)."""
    try:
        with open(os.path.join(root, PACKAGE, "hints.dat"), encoding="ascii") as handle:
            data = json.loads(zlib.decompress(base64.b64decode("".join(handle.read().split()))).decode("utf-8"))
        return list(data["blocks"])
    except Exception:
        return []


def results(root: str) -> list:
    """(test name, 'passed' | 'failed' | 'skipped') of every test in TESTS."""
    with tempfile.TemporaryDirectory() as tmp:
        report = os.path.join(tmp, "report.xml")
        run = subprocess.run(PYTEST + [TESTS, f"--junitxml={report}"], cwd=root, env=ENV,
                             capture_output=True, text=True)
        if not os.path.exists(report):
            sys.exit("pytest did not run:\n" + (run.stderr or run.stdout).strip()[-2000:])
        out = []
        for case in ET.parse(report).iter("testcase"):
            state = "passed"
            for child in case:
                if child.tag in ("failure", "error"):
                    state = "failed"
                elif child.tag == "skipped" and state == "passed":
                    state = "skipped"
            out.append((case.get("name").split("[")[0], state))
        return out


def collect(root: str) -> list:
    """The names of all tests in TESTS, without running them."""
    out = subprocess.run(PYTEST + [TESTS, "--collect-only"], cwd=root, env=ENV, capture_output=True, text=True).stdout
    names = []
    for line in out.splitlines():
        if "::" in line:
            name = line.split("::")[-1].split("[")[0].strip()
            if name not in names:
                names.append(name)
    return names


def status(root: str, task: str = None) -> tuple:
    """([(block or task, state, note)], the first block to do): what the overview shows."""
    empty = empty_blocks(root)
    groups = {}
    for name, state in results(root):
        for key in keys_of(name):
            groups.setdefault(key, []).append(state)
    for block in list(empty) + all_blocks(root):
        groups.setdefault(block, [])
    keys = [k for k in groups if task is None or task_of(k) == task]
    rows, first = [], None
    for key in sorted(keys, key=lambda k: (task_of(k).replace("Z", "99").zfill(3), not k[0].isdigit(), k)):
        states = groups[key]
        passed, skipped = states.count("passed"), states.count("skipped")
        if key in empty:
            state, note = "empty", f"raise NotImplementedError in {empty[key]}"
        elif not states and f"task {task_of(key)}" in groups:
            state, note = "written", f"checked by the tests of {label('task ' + task_of(key))} below"
        elif not states:
            state, note = "written", "no test: the handout says how to check it"
        elif skipped and passed + skipped == len(states):
            state, note = "skipped", f"{skipped} need ROS 2: source install/setup.bash"
        elif passed == len(states):
            state, note = "passes", f"{passed} of {len(states)}"
        else:
            state, note = "fails", f"{passed} of {len(states)} pass"
        if first is None and state in ("empty", "fails") and key[0].isdigit():
            first = key
        rows.append((key, state, note + ("   (its blocks together)" if key.startswith("task") else "")))
    return rows, first


def overview(root: str, task: str = None) -> int:
    """One line per block, and per task for the tests of its blocks together."""
    rows, first = status(root, task)
    if not rows:
        print(f"No block of task {task}.")
        return 0
    print(f"{'STUDENT':9s}{'state':10s}tests")
    for key, state, note in rows:
        print(f"{label(key):9s}{state:10s}{note}")
    if first:
        print(f"\nNext:  python3 check.py {first}   (or ros2 run {PACKAGE} check.py {first})")
    return 0


ICONS = {"empty": "⬜", "written": "📝", "passes": "✅", "fails": "❌", "skipped": "⏭", "waits": "⏳"}


def github(root: str) -> int:
    """For GitHub Actions: the overview as a table in the summary of the run. 1 if a block you wrote fails;
    an empty block is no failure, nor are the tests of a task while one of its blocks is still empty."""
    rows, _ = status(root)
    open_tasks = {task_of(key) for key, state, _ in rows if state == "empty"}
    failing = [key for key, state, _ in rows
               if state == "fails" and not (key.startswith("task") and task_of(key) in open_tasks)]
    lines = ["### STUDENT blocks", "", "| STUDENT | state | tests |", "|---|---|---|"]
    for key, state, note in rows:
        if state == "fails" and key not in failing:
            state, note = "waits", "for the empty blocks of this task"
        lines.append(f"| {label(key)} | {ICONS[state]} {state} | {note.strip()} |")
    if failing:
        lines += ["", "Fails: " + ", ".join(label(k) for k in failing)
                  + ". On your computer `python3 check.py <block>` shows what goes wrong."]
    text = "\n".join(lines) + "\n"
    print(text)
    if os.environ.get("GITHUB_STEP_SUMMARY"):
        with open(os.environ["GITHUB_STEP_SUMMARY"], "a", encoding="utf-8") as handle:
            handle.write(text)
    return 1 if failing else 0


def block(root: str, what: str) -> int:
    """The tests of one block, with pytest's report of what went wrong."""
    empty = empty_blocks(root)
    if what in empty:
        print(f"STUDENT {what} is still empty: {empty[what]} still has its raise NotImplementedError.\n"
              f"Put your code in its place, then check again. Stuck?  python3 hint.py {what}")
        return 0
    names = collect(root)
    chosen = [n for n in names if what in keys_of(n)]
    if not chosen:
        task = task_of(what)
        chosen = [n for n in names if any(task_of(k) == task and not k[0].isdigit() for k in keys_of(n))]
        if not chosen:
            print(f"STUDENT {what} has no test: the handout says how to check it.")
            return 0
        print(f"STUDENT {what} has no test of its own. These are the tests of {label('task ' + task)}: they also "
              "need the other blocks there.\n", flush=True)
    code = subprocess.run(PYTEST + ["--tb=short"] + [f"{TESTS}::{n}" for n in chosen], cwd=root, env=ENV).returncode
    verdict = "all tests pass." if code == 0 else \
        f"not yet. The lines with E say what is wrong; python3 hint.py {what} helps."
    print(f"\nSTUDENT {what}: {verdict}")
    return 0                                   # 0 also for a failing test: ros2 run would add a message of its own


def main(argv=None) -> int:
    args = sys.argv[1:] if argv is None else argv
    root = find_root()
    if not args:
        return overview(root)
    if args[0] == "--github":
        return github(root)
    what = args[0].upper().removeprefix("STUDENT").strip()
    if what == "EXTRA":
        what = "Z"
    if re.fullmatch(r"[\dZ]+", what):
        return overview(root, what)
    if not re.fullmatch(r"[\dZ]+\.\d+", what):
        sys.exit(f"Which block? e.g.  python3 check.py 1.3  or a whole task:  python3 check.py 1  (not '{args[0]}')")
    return block(root, what)


if __name__ == "__main__":
    sys.exit(main())
