#!/usr/bin/env python3
"""Shows a tab's parts' logs as they grow, keeping only the lines that matter.

    log_view.py robot|scenario <log folder> <part> [<part> ...]

robot:    lines with a warning, an error or a state change (connected, started, ready, ...),
          each with its part's name in front; noisy repeats are dropped
scenario: every line (the story of the run is already one short line per event)
A part's "### STOPPED" line is always shown, with the 15 lines before it.
"""
import collections
import os
import re
import sys
import time

KEEP = re.compile(r"error|fail|warn|fatal|refus|stopp|missing|not found|cannot|timed out|"
                  r"connected|started|starting|ready|spawn|waiting|running|up\.|"
                  r"\bok\b|creating|bridg|loaded|plugin|"
                  r"taking off|flying|landing|landed|slam|is active|odometry|"
                  r"survey|explor|frontier|map saved|recording|pictures|"
                  r"driving|stopped|offboard|amcl|initial pose|the rover's map|goal",
                  re.IGNORECASE)
DROP = re.compile(r"^\s*$")


def follow(view, folder, parts, poll_s=0.3, out=sys.stdout, once=False):
    """Print the parts' new lines as they come (once=True: what is there now, then return)."""
    handles, recent, last = {}, {p: collections.deque(maxlen=15) for p in parts}, {}
    width = max(len(p) for p in parts)
    while True:
        for part in parts:
            if part not in handles:
                try:
                    handles[part] = open(os.path.join(folder, f"{part}.log"), errors="replace")
                except OSError:
                    continue
            for line in handles[part].readlines():
                line = line.rstrip("\n")
                if DROP.match(line):
                    continue
                if line.startswith("### STOPPED"):
                    for old in recent[part]:
                        out.write(f"{part:<{width}} | {old}\n")
                    out.write(f"{part:<{width}} | {line}\n")
                    recent[part].clear()
                    continue
                recent[part].append(line)
                if view == "scenario":
                    out.write(line + "\n")
                elif KEEP.search(line) and last.get(part) != line:
                    out.write(f"{part:<{width}} | {line}\n")
                    last[part] = line
                    recent[part].clear()
        out.flush()
        if once:
            return
        time.sleep(poll_s)


def main(argv=None):
    argv = sys.argv[1:] if argv is None else argv
    if len(argv) < 3 or argv[0] not in ("robot", "scenario"):
        print(__doc__, file=sys.stderr)
        return 2
    try:
        follow(argv[0], argv[1], argv[2:])
    except KeyboardInterrupt:
        pass
    return 0


if __name__ == "__main__":
    sys.exit(main())
