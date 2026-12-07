"""Status: illustrative. Probe: puts mutmut's mutants/ first on the path and sets the mutant named by MUTANT."""
import os
import sys

sys.path.insert(0, os.path.abspath('mutants'))
from mutmut.mutation.trampoline import set_mutant_under_test  # noqa: E402

set_mutant_under_test(os.environ.get('MUTANT', ''))


def pytest_runtest_setup(item):
    set_mutant_under_test(os.environ.get('MUTANT', ''))


def pytest_collection(session):
    sys.path.insert(0, os.path.abspath('mutants'))


import pathplannerlib  # noqa: E402,F401 - from mutants/, so its submodules come from there too
