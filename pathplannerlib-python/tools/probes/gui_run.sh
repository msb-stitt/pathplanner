#!/bin/zsh
# Runs the scenarios on the paths and autos PathPlanner's GUI saved, in gui/: makes a worktree of
# this commit at <worktree>, puts gui/'s files in place of the features and differential projects'
# own, has the Java library write its traces from them, and holds the Python library to those
# traces with its whole test suite. JAVA_HOME names a Java 25.
#
#   gui_run.sh <worktree>
set -e
wt=$1 here=${0:A:h}
git -C "$here" worktree add --detach "$wt" HEAD
for project in features differential; do
  deploy=$wt/pathplannerlib-python/tests/e2e/projects/$project/src/main/deploy/pathplanner
  for f in "$here"/gui/paths/*.path "$here"/gui/autos/*.auto; do
    kind=${${f:h}:t}
    [ -f "$deploy/$kind/${f:t}" ] && cp "$f" "$deploy/$kind/"
  done
done
(cd "$wt/pathplannerlib" && PARITY_WRITE=1 ./gradlew test --rerun-tasks)
git -C "$wt" status --short -- pathplannerlib-python/tests/e2e/traces
(cd "$wt/pathplannerlib-python" && uv sync --quiet && .venv/bin/python -m pytest -q -p no:cacheprovider)
