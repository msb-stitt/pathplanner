#!/bin/zsh
# Has PathPlanner's GUI, v2026.1.2, save each named path or auto from its model, so the file holds
# what the GUI writes. The GUI's window is at (116, 116) on screen, 1280 pt x 720 pt, with the
# project open and its searches empty. A path is opened, given a rotation target and the target
# undone; an auto is opened, its Reset Odometry ticked or unticked and that undone. Then back to the
# project. Prints each name and the files the GUI wrote.
#
#   gui_resave.sh paths|autos <the project's deploy/pathplanner> <a Python with Pillow> <name>...
kind=$1 dir=$2/$1 py=$3; shift 3
stamp=$(mktemp)
for name in "$@"; do
  touch "$stamp"; sleep 1.1
  if [ "$kind" = paths ]; then
    cliclick c:432,247; sleep 0.4; cliclick kd:cmd t:a ku:cmd; cliclick t:"$name"; sleep 1.2
    cliclick c:284,459; sleep 2.5
    cliclick c:1318,397; sleep 1.2; cliclick kd:cmd t:z ku:cmd; sleep 1.2
  else
    cliclick c:1068,247; sleep 0.4; cliclick kd:cmd t:a ku:cmd; cliclick t:"$name"; sleep 1.2
    cliclick c:921,400; sleep 2.5
    col=$(mktemp).png
    screencapture -x -R 790,280,20,520 "$col"
    y=$("$py" "${0:A:h}/gui_find_checkbox.py" "$col")
    if [ -z "$y" ]; then echo "$name: no editor or checkbox found"; continue; fi
    cliclick c:800,${y%.*}; sleep 1.2; cliclick kd:cmd t:z ku:cmd; sleep 1.2
  fi
  cliclick c:144,172; sleep 1.2
  echo "$name -> $(find "$dir" -newer "$stamp" -type f -exec basename {} \; | tr '\n' ' ')"
done
