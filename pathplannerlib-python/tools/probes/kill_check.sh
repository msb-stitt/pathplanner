#!/bin/bash
# Status: illustrative.
# Probe: for each mutant name on stdin, the first of the scenarios named as arguments that it fails,
# by more than 1e-9. Run from pathplannerlib-python, with mutmut's mutants/ copy made. It places
# mutant_check.py in tests/ as probe_mutant_test.py for the run and removes that file after.
set -u
cp tools/probes/mutant_check.py tests/probe_mutant_test.py
trap 'rm -f tests/probe_mutant_test.py' EXIT
while read -r m; do
  hit=none
  for sc in "$@"; do
    r=$(SCENARIO=$sc MUTANT="$m" .venv/bin/python -m pytest -q -s tests/probe_mutant_test.py 2>&1 | grep MUTANTDIFF | sed 's/^MUTANTDIFF [^ ]* //')
    d=$(echo "$r" | sed 's/^(\([^,]*\),.*/\1/')
    if python3 -c "import sys; d=sys.argv[1]; sys.exit(0 if d in ('inf','nan') or (d.replace('.','',1).replace('e-','',1).isdigit() and float(d) > 1e-9) else 1)" "$d" 2>/dev/null; then hit="$sc $r"; break; fi
  done
  echo "${m##*ǁ} :: $hit"
done
