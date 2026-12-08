"""Under mutmut, ends a mutant's worker whose memory passes MEMORY_LIMIT_BYTES as mutmut ends one past
its CPU-time limit, with SIGXCPU, which mutmut counts as a timeout. A mutant that loops for ever
while it grows a list reached 11.5 GB before its CPU-time limit, and on GitHub's runner the job was
killed. The whole suite peaks near 124 MiB."""

import os
import resource
import signal
import sys
import threading
import time

import pytest

MEMORY_LIMIT_BYTES = 2 * 2**30
CHECK_PERIOD_S = 0.2

_watchedPid = 0


def _peakBytes() -> int:
    """The process's peak resident memory: getrusage gives it in bytes on macOS, KiB on Linux."""
    peak = resource.getrusage(resource.RUSAGE_SELF).ru_maxrss
    return peak if sys.platform == "darwin" else peak * 1024


def _watch() -> None:
    while _peakBytes() <= MEMORY_LIMIT_BYTES:
        time.sleep(CHECK_PERIOD_S)
    os.kill(os.getpid(), signal.SIGXCPU)


@pytest.fixture(autouse=True)
def memory_watchdog() -> None:
    """Starts the watch once in each process mutmut runs a mutant in; mutmut forks that process
    for each mutant, and a thread does not survive a fork."""
    global _watchedPid  # pylint: disable=global-statement
    if os.environ.get("MUTANT_UNDER_TEST") and _watchedPid != os.getpid():
        _watchedPid = os.getpid()
        threading.Thread(target=_watch, daemon=True).start()
