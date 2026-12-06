#!/usr/bin/env python3
"""Model weights: downloaded once by ./run setup into weights/, checked by checksum.

    weights.py fetch   download what weights.lock lists and is missing or wrong
    weights.py check   exit 1 when a listed file is missing or its checksum is wrong

weights.lock lines: <file name> <sha256> <url> (# starts a comment). A run never downloads: it
only reads weights/. Standard library only.
"""
import hashlib
import os
import sys
import urllib.request

REPO = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
LOCK = os.path.join(REPO, "weights.lock")
CACHE = os.path.join(REPO, "weights")


def entries(path=LOCK):
    """[(file name, sha256, url)] from the lock file."""
    out = []
    with open(path) as handle:
        for number, line in enumerate(handle, 1):
            line = line.split("#", 1)[0].strip()
            if not line:
                continue
            parts = line.split()
            if len(parts) != 3 or len(parts[1]) != 64:
                raise ValueError(f"{path}:{number}: want '<file> <sha256> <url>', got {line!r}")
            out.append(tuple(parts))
    return out


def sha256(path):
    digest = hashlib.sha256()
    with open(path, "rb") as handle:
        for block in iter(lambda: handle.read(1 << 20), b""):
            digest.update(block)
    return digest.hexdigest()


def problems(cache=CACHE, lock=LOCK):
    """[(file name, what is wrong)] for every listed file that is missing or wrong."""
    out = []
    for name, digest, _ in entries(lock):
        path = os.path.join(cache, name)
        if not os.path.isfile(path):
            out.append((name, "missing"))
        elif sha256(path) != digest:
            out.append((name, "checksum differs"))
    return out


def fetch(cache=CACHE, lock=LOCK):
    os.makedirs(cache, exist_ok=True)
    listed = entries(lock)
    if not listed:
        print("weights: none needed yet (weights.lock is empty)")
        return 0
    wrong = dict(problems(cache, lock))
    for name, digest, url in listed:
        path = os.path.join(cache, name)
        if name not in wrong:
            print(f"weights: {name} ok")
            continue
        print(f"weights: downloading {name} from {url}")
        os.makedirs(os.path.dirname(path), exist_ok=True)
        part = path + ".part"
        urllib.request.urlretrieve(url, part)
        got = sha256(part)
        if got != digest:
            os.remove(part)
            print(f"weights: {name}: checksum {got} is not the pinned {digest}", file=sys.stderr)
            return 1
        os.replace(part, path)
    return 0


def main(argv=None):
    argv = sys.argv[1:] if argv is None else argv
    if argv == ["fetch"]:
        return fetch()
    if argv == ["check"]:
        wrong = problems()
        for name, what in wrong:
            print(f"weights/{name}: {what}")
        return 1 if wrong else 0
    print(__doc__, file=sys.stderr)
    return 2


if __name__ == "__main__":
    sys.exit(main())
