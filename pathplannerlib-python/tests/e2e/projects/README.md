# The end-to-end tests' projects

Each folder here is a project whose `src/main/deploy` holds the files the libraries read: paths,
autos, Choreo trajectories, a navigation grid and the GUI's `settings.json`. A scenario names its
project.

`make.py` writes them, by hand to the format the libraries read, to reach the libraries'
features and their edge cases; none was made in PathPlanner's GUI or in Choreo. The files
`features`' README names came from PathPlanner's `examples/java`. Run `make.py` again after
changing it.
