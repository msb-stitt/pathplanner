"""
Writes the end-to-end tests' projects beside itself: the paths, autos and Choreo trajectories of
features and differential, written by hand to the format the libraries read to reach their
features and edge cases; features' NoPointZones.path, a path file with no pointTowardsZones, as
files from before them were; differential's settings.json, for a differential robot; pathfind's
navgrid.json, pathfind_coarse's in 1 m nodes, pathfind_edge's with obstacles at the field's
edges, pathfind_ragged's with rows of different lengths, pathfind_diagonal's of walls of cells
touching at their corners, pathfind_full's of obstacles alone, pathfind_narrow's one node wide,
and navgrid_broken's, which does not parse as one;
chooser's autos folder, with an auto that does not parse, a file that is not an auto, a folder
named as one, an auto named with a dot, one with no resetOdom, and one named XXXX, the text mutmut
puts in place of a string; a project holding only a settings.json for each drive motor type the GUI offers; and
nofriction's, for wheels with no friction, and nomass's, for a robot of no mass, with pathfind's
navigation grid; slow's, for a robot of 0.8 m/s and a 0.5 A current limit; and cim_limit's, for
CIMs held to 200 A, whose current at the brownout voltage is below it. Run it from anywhere.
"""
import json
import pathlib

HERE = pathlib.Path(__file__).resolve().parent
MOTORS = ('krakenX60', 'krakenX60FOC', 'falcon500', 'falcon500FOC', 'vortex', 'NEO', 'CIM',
          'miniCIM')


def point(p):
    return None if p is None else {'x': p[0], 'y': p[1]}


def waypoint(ax, ay, prev=None, nxt=None, linked=None):
    return {'anchor': point((ax, ay)), 'prevControl': point(prev), 'nextControl': point(nxt),
            'isLocked': False, 'linkedName': linked}


def constraints(v, a, av, aa, nominal=12.0, unlimited=False):
    return {'maxVelocity': v, 'maxAcceleration': a, 'maxAngularVelocity': av,
            'maxAngularAcceleration': aa, 'nominalVoltage': nominal, 'unlimited': unlimited}


def path(waypoints, rotation_targets=(), zones=(), point_towards=(), markers=(),
         global_constraints=None, goal=None, ideal=None, reversed_=False, version='2025.0'):
    return {
        'version': version, 'waypoints': waypoints, 'rotationTargets': list(rotation_targets),
        'constraintZones': list(zones), 'pointTowardsZones': list(point_towards),
        'eventMarkers': list(markers),
        'globalConstraints': global_constraints or constraints(3.0, 3.0, 540.0, 720.0),
        'goalEndState': goal or {'velocity': 0, 'rotation': 0.0}, 'reversed': reversed_,
        'folder': None,
        'idealStartingState': None if ideal == 'none' else ideal or {'velocity': 0, 'rotation': 0.0},
        'useDefaultConstraints': False,
    }


def named(name):
    return {'type': 'named', 'data': {'name': name}}


def wait(t):
    return {'type': 'wait', 'data': {'waitTime': t}}


def follow(name):
    return {'type': 'path', 'data': {'pathName': name}}


def group(kind, *commands):
    return {'type': kind, 'data': {'commands': list(commands)}}


PATHS = {
    'Features': path(
        [waypoint(2.0, 2.0, None, (3.0, 2.0)),
         waypoint(5.0, 3.0, (4.0, 2.2), (6.0, 3.8), 'middle'),
         waypoint(7.0, 6.0, (7.0, 5.0), None)],
        rotation_targets=[{'waypointRelativePos': 0.4, 'rotationDegrees': 45.0},
                          {'waypointRelativePos': 1.0, 'rotationDegrees': 90.0},
                          {'waypointRelativePos': 1.3, 'rotationDegrees': -170.0}],
        zones=[{'name': 'slow', 'minWaypointRelativePos': 0.6, 'maxWaypointRelativePos': 1.2,
                'constraints': constraints(1.5, 2.0, 360.0, 360.0)}],
        point_towards=[{'name': 'speaker', 'fieldPosition': {'x': 8.0, 'y': 1.0},
                        'minWaypointRelativePos': 1.5, 'maxWaypointRelativePos': 1.9,
                        'rotationOffset': 180.0}],
        markers=[
            {'name': 'start shooter', 'waypointRelativePos': 0.2, 'endWaypointRelativePos': None,
             'command': named('shoot')},
            {'name': 'intake zone', 'waypointRelativePos': 0.8, 'endWaypointRelativePos': 1.4,
             'command': group('parallel', named('intake'), wait(0.3))},
            {'name': 'flag', 'waypointRelativePos': 1.1, 'endWaypointRelativePos': None,
             'command': None},
            {'name': 'groups', 'waypointRelativePos': 1.6, 'endWaypointRelativePos': None,
             'command': group('sequential', group('race', wait(0.2), named('intake')),
                              group('deadline', wait(0.1), named('shoot')),
                              {'type': 'unknown', 'data': {}})},
        ],
        goal={'velocity': 0, 'rotation': 90.0}, ideal={'velocity': 0, 'rotation': 30.0}),
    'Reversed': path([waypoint(6.0, 2.0, None, (5.0, 2.0)), waypoint(2.0, 3.0, (3.0, 3.0), None)],
                     reversed_=True, goal={'velocity': 0, 'rotation': 180.0},
                     ideal={'velocity': 0, 'rotation': 180.0}),
    'Unlimited': path([waypoint(1.0, 1.0, None, (2.0, 1.5)), waypoint(4.0, 4.0, (3.5, 3.0), None)],
                      global_constraints=constraints(3.0, 3.0, 540.0, 720.0, 12.0, True)),
    'MovingStart': path(
        [waypoint(1.0, 6.0, None, (2.5, 6.0)), waypoint(5.0, 5.0, (4.0, 5.0), None)],
        goal={'velocity': 1.0, 'rotation': -45.0}, ideal={'velocity': 1.5, 'rotation': 10.0}),
    'OldVersion': path([waypoint(1.0, 1.0, None, (2.0, 1.0)), waypoint(3.0, 1.0, (2.0, 1.0), None)],
                       version='2024.0'),
    'Short': path([waypoint(3.0, 3.0, None, (3.05, 3.0)), waypoint(3.1, 3.0, (3.05, 3.0), None)]),
    'Odd': path(
        [waypoint(1.0, 1.0, None, (6.0, 1.0)), waypoint(2.0, 1.0, (-3.0, 1.0), (2.0, 4.0)),
         waypoint(3.0, 2.0, (3.0, 2.01), None)],
        rotation_targets=[{'waypointRelativePos': 0.37, 'rotationDegrees': 30.0},
                          {'waypointRelativePos': 1.93, 'rotationDegrees': -60.0}]),
    'Tiny': path([waypoint(1.0, 1.0, None, (1.002, 1.0)), waypoint(1.005, 1.0, (1.003, 1.0), None)]),
    'Markers': path([waypoint(1.0, 1.0, None, (1.7, 1.0)), waypoint(3.0, 1.0, (2.3, 1.0), None)],
                    markers=[{'name': 'zone', 'waypointRelativePos': 0.2,
                              'endWaypointRelativePos': 0.6, 'command': None},
                             {'name': 'end', 'waypointRelativePos': 1.0,
                              'endWaypointRelativePos': None, 'command': named('shoot')}]),
    # A rotation target past the last point before the end: one taken by that point, one lost
    'EndTarget': path([waypoint(1.0, 1.0, None, (1.7, 1.0)), waypoint(3.07, 1.0, (2.37, 1.0), None)],
                      rotation_targets=[{'waypointRelativePos': 0.9686, 'rotationDegrees': 20.0}]),
    'LostTarget': path([waypoint(1.0, 1.0, None, (1.7, 1.0)), waypoint(3.03, 1.0, (2.33, 1.0), None)],
                       rotation_targets=[{'waypointRelativePos': 0.9866, 'rotationDegrees': 20.0}]),
    'NoIdeal': path([waypoint(2.0, 2.0, None, (3.0, 2.0)), waypoint(5.0, 3.0, (4.0, 3.0), None)],
                    ideal='none'),
    # Markers whose first event lies past the path's middle, a zone that starts and ends at 0, and a
    # zone that cancels its command
    'LateMarker': path([waypoint(1.0, 1.0, None, (1.7, 1.0)), waypoint(3.0, 1.0, (2.3, 1.0), None)],
                       markers=[{'name': 'late', 'waypointRelativePos': 0.9,
                                 'endWaypointRelativePos': None, 'command': None}]),
    'StartZone': path([waypoint(1.0, 1.0, None, (1.7, 1.0)), waypoint(3.0, 1.0, (2.3, 1.0), None)],
                      markers=[{'name': 'start', 'waypointRelativePos': 0.0,
                                'endWaypointRelativePos': 0.0, 'command': named('shoot')}]),
    'ZonedCommand': path([waypoint(1.0, 1.0, None, (1.7, 1.0)), waypoint(3.0, 1.0, (2.3, 1.0), None)],
                         markers=[{'name': 'zoned', 'waypointRelativePos': 0.2,
                                   'endWaypointRelativePos': 0.6, 'command': named('shoot')}]),
    # Straight, so its points fall every 0.05 of its length: rotation targets at its start, 0.001
    # past it, and on a constraint zone's and point-towards zones' edges, one zone from its start
    'TargetEdges': path([waypoint(1.0, 1.0, None, (2.0, 1.0)), waypoint(4.0, 1.0, (3.0, 1.0), None)],
                  rotation_targets=[{'waypointRelativePos': 0.0, 'rotationDegrees': 10.0},
                                    {'waypointRelativePos': 0.001, 'rotationDegrees': 20.0},
                                    {'waypointRelativePos': 0.52, 'rotationDegrees': 30.0},
                                    {'waypointRelativePos': 0.8, 'rotationDegrees': 40.0}],
                  zones=[{'name': 'edge', 'minWaypointRelativePos': 0.2,
                          'maxWaypointRelativePos': 0.52,
                          'constraints': constraints(1.0, 1.5, 200.0, 300.0)}],
                  point_towards=[{'name': 'first', 'fieldPosition': {'x': 2.0, 'y': 3.0},
                                  'minWaypointRelativePos': 0.0, 'maxWaypointRelativePos': 0.1,
                                  'rotationOffset': 0.0},
                                 {'name': 'edges', 'fieldPosition': {'x': 3.0, 'y': 3.0},
                                  'minWaypointRelativePos': 0.52, 'maxWaypointRelativePos': 0.8,
                                  'rotationOffset': 30.0}]),
    # A sharp corner inside a constraint zone and a point-towards zone
    'Corner': path([waypoint(1.0, 1.0, None, (2.0, 1.0)), waypoint(3.0, 1.0, (2.9, 1.0), (3.0, 1.1)),
                    waypoint(3.0, 3.0, (3.0, 2.0), None)],
                   zones=[{'name': 'corner', 'minWaypointRelativePos': 0.5,
                           'maxWaypointRelativePos': 1.5,
                           'constraints': constraints(1.0, 1.5, 200.0, 300.0)}],
                   point_towards=[{'name': 'corner', 'fieldPosition': {'x': 5.0, 'y': 0.0},
                                   'minWaypointRelativePos': 0.5, 'maxWaypointRelativePos': 1.5,
                                   'rotationOffset': 0.0}]),
    # Tiny, its only points its ends, inside a constraint zone
    'TinyZone': path([waypoint(1.0, 1.0, None, (1.002, 1.0)), waypoint(1.005, 1.0, (1.003, 1.0), None)],
                     zones=[{'name': 'all', 'minWaypointRelativePos': 0.0,
                             'maxWaypointRelativePos': 1.0,
                             'constraints': constraints(1.0, 1.5, 200.0, 300.0)}]),
    # A marker whose command follows a path, which has no Choreo trajectory of its name
    'PathMarker': path([waypoint(1.0, 1.0, None, (1.7, 1.0)), waypoint(3.0, 1.0, (2.3, 1.0), None)],
                       markers=[{'name': 'follow', 'waypointRelativePos': 0.5,
                                 'endWaypointRelativePos': None, 'command': follow('Short')}]),
    'DriveEvent': path(
        [waypoint(2.0, 2.0, None, (3.0, 2.0)), waypoint(5.0, 3.0, (4.0, 3.0), None)],
        markers=[{'name': 'drive', 'waypointRelativePos': 0.5, 'endWaypointRelativePos': None,
                  'command': named('driving')}]),
}


GROUPS = ('sequential', 'parallel', 'race', 'deadline')


def auto(command, reset_odom=True, choreo=False, version='2025.0'):
    return {'version': version, 'command': command, 'resetOdom': reset_odom, 'folder': None,
            'choreoAuto': choreo}


AUTOS = {
    'Everything': auto(group('sequential', follow('MovingStart'), wait(0.2), named('shoot'),
                             group('parallel', follow('Short'), named('intake')),
                             group('race', wait(0.5), named('intake')),
                             group('deadline', wait({'exp': '0.3 s', 'val': 0.3}),
                                   named('shoot')))),
    'NoReset': auto(group('sequential', follow('Unlimited')), reset_odom=False),
    'Empty': auto(group('sequential')),
    'OldVersion': auto(group('sequential'), version='2024.0'),
    'ChoreoAuto': auto(group('sequential', follow('Simple'), named('shoot')), choreo=True),
    'ChoreoTooNew': auto(group('sequential', follow('TooNew')), choreo=True),
    'OldPathAuto': auto(group('sequential', follow('OldVersion'))),
    # Each kind of group around a path, and around a Choreo path, for the groups' arguments
    **{f'Group {kind}': auto(group(kind, follow('Short'))) for kind in GROUPS},
    **{f'ChoreoGroup {kind}': auto(group(kind, follow('Simple')), choreo=True) for kind in GROUPS},
    'Waits': auto(group('sequential', wait(0.25), wait(0.5))),
    'FeaturesAuto': auto(group('sequential', follow('Features'), follow('Reversed'))),
}


def sample(t, x, y, heading, vx, vy, omega):
    return {'t': t, 'x': x, 'y': y, 'heading': heading, 'vx': vx, 'vy': vy, 'omega': omega,
            'ax': 0.0, 'ay': 0.0, 'alpha': 0.0, 'fx': [10.0, 10.0, 10.0, 10.0],
            'fy': [0.0, 1.0, 0.0, -1.0]}


def choreo(version, splits, events):
    samples = []
    for i in range(11):
        t = 0.1 * i
        samples.append(sample(t, 1.0 + 1.5 * t, 2.0 + 0.5 * t, 0.3 * t,
                              1.5 if 0 < i < 10 else 0.0, 0.5 if 0 < i < 10 else 0.0,
                              0.3 if 0 < i < 10 else 0.0))
    return {'name': 'Simple', 'version': version,
            'trajectory': {'samples': samples, 'splits': splits}, 'events': events}


def event(name, target, offset, command):
    return {'name': name, 'from': {'target': None, 'targetTimestamp': target,
                                   'offset': {'exp': f'{offset} s', 'val': offset}},
            'event': command}


def edges():
    """
    A trajectory that starts moving, at speeds of 1e-6 m/s and 0.5 m/s across the heading's
    threshold, split at samples 3 and 7, with events at a split's start and end and one whose
    command follows a Choreo trajectory.
    """
    velocities = [(0.5, 0.3), (0.0, 1e-6), (0.0, 0.5)] + [(1.0, 0.2)] * 7 + [(0.0, 0.0)]
    samples = []
    for i, (vx, vy) in enumerate(velocities):
        t = 0.1 * i
        s = sample(t, 1.0 + t, 2.0 + 0.2 * t, 0.1 * t, vx, vy, 0.1)
        s['fx'] = [10.0, 20.0, 30.0, 40.0]
        samples.append(s)
    return {'name': 'Edges', 'version': 1, 'trajectory': {'samples': samples, 'splits': [3, 7]},
            'events': [event('start', 0.0, 0.0, None), event('edge', 0.2, 0.0, None),
                       event('next', 0.3, 0.0, None), event('path', 0.5, 0.0, follow('Simple'))]}


def two_wheels():
    """choreo's trajectory with two wheels' forces, each with a y part."""
    traj = choreo(1, [], [])
    for i, sample_ in enumerate(traj['trajectory']['samples']):
        sample_['fx'], sample_['fy'] = [10.0, 12.0], [1.0 + 0.1 * i, -2.0]
    return traj


def no_forces():
    """choreo's trajectory with no module forces."""
    traj = choreo(1, [], [])
    for sample_ in traj['trajectory']['samples']:
        sample_['fx'], sample_['fy'] = [], []
    return traj


CHOREO = {
    'Simple': choreo(1, [0, 4], [event('mark', 0.2, 0.05, named('shoot')),
                                 event('late', 0.6, 0.0, None)]),
    'NoSplits': choreo(0, [], []),
    'TooNew': choreo(4, [], []),
    'Version3': choreo(3, [], []),
    'TextVersion': choreo('2', [], []),
    'NoVersion': {k: v for k, v in choreo(0, [], []).items() if k != 'version'},
    'NoEvents': {k: v for k, v in choreo(1, [], []).items() if k != 'events'},
    'Edges': edges(),
    # Names with a dot that is not a split's and of digits alone
    'Two.Part': choreo(1, [0, 4], []),
    '42': choreo(1, [], []),
    # A differential trajectory's two wheels, and one with no module forces
    'Wheels': two_wheels(),
    'NoForces': no_forces(),
}


def deploy(project: str) -> pathlib.Path:
    return HERE / project / 'src' / 'main' / 'deploy'


def write(path: pathlib.Path, content) -> None:
    path.parent.mkdir(parents=True, exist_ok=True)
    path.write_text(json.dumps(content, indent=2) + '\n')


def navgrid_edge() -> dict:
    """
    An 8 m by 4 m field in 0.25 m nodes with obstacles at its left and bottom edges, and a block
    whose middle cells have only obstacles around them.
    """
    nodes_x, nodes_y = 32, 16
    grid = [[False] * nodes_x for _ in range(nodes_y)]
    for row in range(6, 10):
        grid[row][0] = grid[row][1] = True
    for row in range(0, 4):
        grid[row][20] = grid[row][21] = True
    for row in range(4, 8):
        for col in range(10, 14):
            grid[row][col] = True
    return {'field_size': {'x': 8.0, 'y': 4.0}, 'nodeSizeMeters': 0.25, 'grid': grid}


def navgrid_diagonal() -> dict:
    """
    An 8 m by 4 m field in 0.25 m nodes with two walls of cells touching only at their corners, one
    rising to the right with a gap above it and one falling to the right with a gap below it, so a
    path must go around each wall's end rather than between its cells.
    """
    nodes_x, nodes_y = 32, 16
    grid = [[False] * nodes_x for _ in range(nodes_y)]
    for row in range(0, 12):
        grid[row][4 + row] = True
    for row in range(4, 16):
        grid[row][31 - row] = True
    return {'field_size': {'x': 8.0, 'y': 4.0}, 'nodeSizeMeters': 0.25, 'grid': grid}


def navgrid_ragged() -> dict:
    """
    pathfind_edge's grid with its first row 4 nodes longer than the others and its second 4 nodes
    shorter, as no GUI writes it: the libraries take the grid's width from its first row.
    """
    grid = navgrid_edge()
    grid['grid'][0] = grid['grid'][0] + [False] * 4
    grid['grid'][1] = grid['grid'][1][:-4]
    return grid


def navgrid() -> dict:
    """An 8 m by 4 m field in 0.25 m nodes, with a wall open at its top and a block."""
    nodes_x, nodes_y = 32, 16
    grid = [[False] * nodes_x for _ in range(nodes_y)]
    for row in range(0, 11):
        grid[row][14] = grid[row][15] = True
    for row in range(10, 13):
        for col in range(22, 26):
            grid[row][col] = True
    return {'field_size': {'x': 8.0, 'y': 4.0}, 'nodeSizeMeters': 0.25, 'grid': grid}


def main() -> None:
    features_settings = json.loads((deploy('features') / 'pathplanner' / 'settings.json').read_text())
    for project in ('features', 'differential'):
        for folder, files, suffix in (('pathplanner/paths', PATHS, '.path'),
                                      ('pathplanner/autos', AUTOS, '.auto'),
                                      ('choreo', CHOREO, '.traj')):
            for name, content in files.items():
                write(deploy(project) / folder / (name + suffix), content)
    # A path file with no pointTowardsZones, as files before them
    old = {k: v for k, v in PATHS['Short'].items() if k != 'pointTowardsZones'}
    write(deploy('features') / 'pathplanner' / 'paths' / 'NoPointZones.path', old)
    write(deploy('differential') / 'pathplanner' / 'settings.json',
          dict(features_settings, holonomicMode=False, driveMotorType='NEO', robotMass=50.0,
               robotMOI=4.0, maxDriveSpeed=4.0, driveGearing=8.45, driveWheelRadius=0.0762))
    for motor in MOTORS:
        write(deploy('motor_' + motor) / 'pathplanner' / 'settings.json',
              dict(features_settings, driveMotorType=motor))
    write(deploy('pathfind') / 'pathplanner' / 'settings.json', features_settings)
    write(deploy('pathfind') / 'pathplanner' / 'navgrid.json', navgrid())
    write(deploy('pathfind_coarse') / 'pathplanner' / 'settings.json', features_settings)
    write(deploy('pathfind_coarse') / 'pathplanner' / 'navgrid.json',
          {'field_size': {'x': 8.0, 'y': 4.0}, 'nodeSizeMeters': 1.0,
           'grid': [[False] * 8 for _ in range(4)]})
    write(deploy('pathfind_edge') / 'pathplanner' / 'settings.json', features_settings)
    write(deploy('pathfind_edge') / 'pathplanner' / 'navgrid.json', navgrid_edge())
    write(deploy('pathfind_diagonal') / 'pathplanner' / 'settings.json', features_settings)
    write(deploy('pathfind_diagonal') / 'pathplanner' / 'navgrid.json', navgrid_diagonal())
    write(deploy('pathfind_ragged') / 'pathplanner' / 'settings.json', features_settings)
    write(deploy('pathfind_ragged') / 'pathplanner' / 'navgrid.json', navgrid_ragged())
    write(deploy('pathfind_full') / 'pathplanner' / 'settings.json', features_settings)
    write(deploy('pathfind_full') / 'pathplanner' / 'navgrid.json',
          {'field_size': {'x': 8.0, 'y': 4.0}, 'nodeSizeMeters': 1.0,
           'grid': [[True] * 8 for _ in range(4)]})
    write(deploy('pathfind_narrow') / 'pathplanner' / 'settings.json', features_settings)
    write(deploy('pathfind_narrow') / 'pathplanner' / 'navgrid.json',
          {'field_size': {'x': 1.0, 'y': 4.0}, 'nodeSizeMeters': 1.0,
           'grid': [[True], [False], [False], [False]]})
    write(deploy('navgrid_broken') / 'pathplanner' / 'settings.json', features_settings)
    write(deploy('navgrid_broken') / 'pathplanner' / 'navgrid.json', {'grid': 'not a grid'})
    autos = deploy('chooser') / 'pathplanner' / 'autos'
    write(deploy('chooser') / 'pathplanner' / 'settings.json', features_settings)
    write(autos / 'Alpha.auto', AUTOS['Waits'])
    write(autos / 'Beta.auto', AUTOS['Empty'])
    (autos / 'Broken.auto').write_text('{"version": \n')
    (autos / 'notes.txt').write_text('Not an auto.\n')
    write(autos / 'Folder.auto' / 'Inside.auto', AUTOS['Empty'])
    write(autos / 'Two.Part.auto', AUTOS['Empty'])
    write(autos / 'XXXX.auto', AUTOS['Empty'])
    write(autos / 'NoReset.auto', {k: v for k, v in AUTOS['Waits'].items() if k != 'resetOdom'})
    write(deploy('nofriction') / 'pathplanner' / 'settings.json',
          dict(features_settings, wheelCOF=0.0))
    write(deploy('nomass') / 'pathplanner' / 'settings.json', dict(features_settings, robotMass=0.0))
    write(deploy('nomass') / 'pathplanner' / 'navgrid.json', navgrid())
    write(deploy('slow') / 'pathplanner' / 'settings.json',
          dict(features_settings, maxDriveSpeed=0.8, driveCurrentLimit=0.5))
    write(deploy('cim_limit') / 'pathplanner' / 'settings.json',
          dict(features_settings, driveMotorType='CIM', driveCurrentLimit=200.0))
    write(deploy('motor_unknown') / 'pathplanner' / 'settings.json',
          dict(features_settings, driveMotorType='steam'))


if __name__ == '__main__':
    main()
