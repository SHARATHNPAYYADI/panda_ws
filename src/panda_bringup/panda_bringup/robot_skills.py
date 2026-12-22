"""
The things the robot can do, with the checks that keep the arm out of trouble.

Every method returns a sentence or a dictionary saying what happened, for Claude to read.
The limits are enforced here, so they hold whatever Claude asks for.
"""
import math

from panda_bringup.move_demo import (CUBE_SIZE, GRASP_OFFSET, MoveDemo, OPEN, READY,
                                     TABLE_HEIGHT, TRAY_FLOOR, TRAY_INNER, TRAY_WALL, TRAY_X,
                                     TRAY_Y)

CUBES = ('red_cube', 'blue_cube')

# Where the hand may work, in metres from the robot base
X_RANGE = (0.25, 0.70)
Y_RANGE = (-0.35, 0.35)
MAX_REACH = 0.75

# The open fingers reach along y, so they need more room along y than along x
CLEAR_X, CLEAR_Y = 0.045, 0.09  # smallest distance to another cube
FINGER_X, FINGER_Y = 0.025, 0.07  # smallest distance from the hand to a tray wall


def in_tray(x, y):
    return abs(x - TRAY_X) < TRAY_INNER / 2 and abs(y - TRAY_Y) < TRAY_INNER / 2


def spot_problem(x, y, others):
    """Say why the hand cannot go down at (x, y), or return None if it can."""
    if not (X_RANGE[0] <= x <= X_RANGE[1] and Y_RANGE[0] <= y <= Y_RANGE[1]
            and math.hypot(x, y) <= MAX_REACH):
        return (f'({x:.3f}, {y:.3f}) is outside the work area: x {X_RANGE}, y {Y_RANGE}, '
                f'at most {MAX_REACH} m from the base')
    dx, dy = abs(x - TRAY_X), abs(y - TRAY_Y)
    outer = TRAY_INNER / 2 + TRAY_WALL
    near_tray = dx < outer + FINGER_X and dy < outer + FINGER_Y
    well_inside = dx <= TRAY_INNER / 2 - FINGER_X and dy <= TRAY_INNER / 2 - FINGER_Y
    if near_tray and not well_inside:
        inner_x, inner_y = TRAY_INNER / 2 - FINGER_X, TRAY_INNER / 2 - FINGER_Y
        out_x, out_y = outer + FINGER_X, outer + FINGER_Y
        return (f'({x:.3f}, {y:.3f}) is too close to a tray wall. Inside the tray use '
                f'x {TRAY_X - inner_x:.3f} to {TRAY_X + inner_x:.3f} and '
                f'y {TRAY_Y - inner_y:.3f} to {TRAY_Y + inner_y:.3f}. Outside it, use '
                f'x above {TRAY_X + out_x:.3f} or y above {TRAY_Y + out_y:.3f}')
    for name, (ox, oy) in others.items():
        if abs(x - ox) < CLEAR_X and abs(y - oy) < CLEAR_Y:
            return (f'({x:.3f}, {y:.3f}) is too close to the {name} at ({ox:.3f}, {oy:.3f}). '
                    f'Keep {CLEAR_X} m away in x or {CLEAR_Y} m in y')
    return None


class RobotSkills:

    def __init__(self):
        self.node = MoveDemo()
        self.node.wait_for_robot()
        if not self.node.add_obstacles():
            raise RuntimeError('MoveIt did not accept the table and tray')
        self.cubes = {}  # name -> (x, y), as last seen or placed
        self.held = None

    def look(self):
        """Report where the cubes are."""
        if self.held is None:
            # Move the arm out of the camera's way
            if not self.node.move_to('ready', READY):
                return 'Could not move the arm out of the way to look'
            self.cubes = {}
            for name in CUBES:
                position = self.node.detect_cube(name.split('_')[0], timeout=5.0)
                if position:
                    self.cubes[name] = position[:2]
        objects = []
        for name in CUBES:
            if name == self.held:
                objects.append({'name': name, 'where': 'held by the gripper'})
            elif name in self.cubes:
                x, y = self.cubes[name]
                objects.append({'name': name, 'x': round(x, 3), 'y': round(y, 3),
                                'where': 'in the tray' if in_tray(x, y) else 'on the table'})
            else:
                objects.append({'name': name, 'where': 'not visible to the camera'})
        return {'objects': objects, 'holding': self.held}

    def pick(self, name):
        """Pick up a cube."""
        if self.held:
            return f'Already holding the {self.held}. Place it first'
        self.look()
        if name not in self.cubes:
            return f'The camera does not see the {name}'
        x, y = self.cubes[name]
        problem = spot_problem(x, y, {k: v for k, v in self.cubes.items() if k != name})
        if problem:
            return f'Cannot pick up the {name}: {problem}'

        def grab():
            if not (self.node.move_gripper(0.022) and self.node.set_attached(name, True)):
                return False
            self.held = name
            return True

        z = TABLE_HEIGHT + CUBE_SIZE / 2 + (TRAY_FLOOR if in_tray(x, y) else 0.0)
        ok = self.node.move_gripper(OPEN) and self.node.go_down_and_up(
            name, x, y, z + GRASP_OFFSET, grab)
        if ok:
            return f'Picked up the {name}'
        if self.held:
            return f'Grabbed the {name} but could not lift it. It is still held'
        return f'Failed to pick up the {name}: no path there'

    def place(self, x, y):
        """Put the held cube down with its centre at (x, y)."""
        if not self.held:
            return 'Not holding anything. Pick a cube first'
        name = self.held
        problem = spot_problem(x, y, {k: v for k, v in self.cubes.items() if k != name})
        if problem:
            return f'Cannot place there: {problem}'

        def release():
            if not self.node.set_attached(name, False):
                return False
            self.held = None
            self.cubes[name] = (x, y)
            return self.node.move_gripper(OPEN)

        floor = TRAY_FLOOR if in_tray(x, y) else 0.0
        z = TABLE_HEIGHT + floor + CUBE_SIZE / 2 + 0.002
        ok = self.node.go_down_and_up('target', x, y, z + GRASP_OFFSET, release)
        if ok:
            return f'Placed the {name} at ({x:.3f}, {y:.3f})'
        if self.held:
            return f'Could not put the {name} there. It is still held, so try another spot'
        return f'Released the {name}, but could not lift the hand afterwards'

    def go_home(self):
        ok = self.node.move_to('ready', READY)
        return 'At the ready pose' if ok else 'Could not reach the ready pose'
