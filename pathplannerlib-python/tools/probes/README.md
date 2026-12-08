# Probes

**Status: illustrative.** The scripts that found the inputs some scenarios hold, and the checks
run on those scenarios before they were kept. The scenarios are the tests; these show where their
inputs came from. Each runs from `pathplannerlib-python`, and the mutant probes need mutmut's
`mutants/` copy, which `ninja mutate` makes.

- `planner_probe.py` and `planner_probe_near.py` run planner mutants on random grids, starts, goals
  and obstacles; `planner_case_steps.py` writes their cases into the `pathfind_replans` scenarios.
- `swerve_probe.py` and `swerve_hand.py` run setpoint generator mutants on random and hand-made
  setpoints. Their cases were written into the setpoint scenarios by hand.
- `path_probe.py` runs path mutants on random paths; `path_case_steps.py` writes its cases as
  `features_path_random`.
- `trajectory_probe.py` runs trajectory mutants on random paths and robots;
  `trajectory_case_steps.py` writes its cases as the `_trajectory_random` scenarios. Of what it
  wrote, a `cim_limit` case whose forces parted from Java's by 1.1e-9 on values near 2e5 N, and a
  `differential` case whose force of 0.145 N, where the acceleration changes sign, parted from
  Java's by 1.3e-9 on Linux, were removed by hand, and a `features` case for
  `PathPlannerTrajectory.__init__`'s mutant 67 was added.
- `equivalent_reasons.py` gives a surviving mutant its line for `../equivalent_mutants.txt`, by
  the mutant's diff.
- `kill_check.sh`, with `mutant_check.py`, reports the first scenario each mutant fails;
  `compare.py` and `records_check.py` show where a scenario parts from Java's trace;
  `mutant_plugin.py` runs the unit tests under a mutant, as a pytest plugin.
- `gui_resave.sh` has PathPlanner's GUI, v2026.1.2, save the `features` project's paths and autos
  from its model, finding an auto's Reset Odometry checkbox by `gui_find_checkbox.py`; `gui/`
  holds what it saved. The GUI did not open the autos whose top command is not a sequential group,
  nor `Everything`, whose wait time is a Choreo expression, so `gui/` lacks them.
  `gui_compare.py` lists where the GUI's files differ from the hand-written ones, and `gui_run.sh`
  runs the scenarios on the GUI's files, in a worktree, both libraries compared.
