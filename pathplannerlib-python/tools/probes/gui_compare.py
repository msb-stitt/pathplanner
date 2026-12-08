"""Prints each value that differs between a project's hand-written paths and autos and the GUI's,
in gui/, by its key, the hand-written value and the GUI's.

    gui_compare.py <the project's deploy/pathplanner>
"""

import json
import pathlib
import sys
from collections.abc import Iterator
from typing import Any


def flat(x: Any, key: str = "") -> Iterator[tuple[str, Any]]:
    if isinstance(x, dict):
        for k, v in x.items():
            yield from flat(v, f"{key}.{k}")
    elif isinstance(x, list):
        if not x:
            yield key, []
        for i, v in enumerate(x):
            yield from flat(v, f"{key}[{i}]")
    else:
        yield key, x


hand = pathlib.Path(sys.argv[1])
gui = pathlib.Path(__file__).parent / "gui"
for f in sorted([*gui.glob("paths/*.path"), *gui.glob("autos/*.auto")]):
    a = dict(flat(json.loads((hand / f.parent.name / f.name).read_text())))
    b = dict(flat(json.loads(f.read_text())))
    diffs = [(k, a.get(k, "<none>"), b.get(k, "<none>")) for k in sorted(set(a) | set(b))]
    diffs = [d for d in diffs if d[1] != d[2]]
    print(f.stem, "" if diffs else "same")  # noqa: T201
    for d in diffs:
        print("   ", *d)  # noqa: T201
