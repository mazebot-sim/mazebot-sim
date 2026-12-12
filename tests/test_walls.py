import math
import random
import unittest
from dataclasses import replace

from mazesim import maze as mz
from mazesim import robot
from mazesim.params import G05
from mazesim.robot import BACKWARD, FORWARD, RobotState, outline
from mazesim.walls import Contacts, WallIndex, _overlap, push_out

DT = 0.005


def corridor(width=0.40):
    """A straight dead end, 3 cells long, entered from the south."""
    return mz.Maze(1, 3, open={(0, 0): {mz.S, mz.N}, (0, 1): {mz.S, mz.N}, (0, 2): {mz.S}},
                   entrance=(0, 0), entrance_dir=mz.S, goal=(0, 2), cell=width)


def run(maze, state, cmd, seconds, p=G05):
    walls, contacts = WallIndex(maze), Contacts()
    for i in range(round(seconds / DT)):
        state = robot.step(state, *cmd, dt=DT, p=p)
        state, touched = push_out(state, walls, p)
        contacts.update(i * DT, state, touched)
        if contacts.stuck:
            break
    return state, contacts


def overlaps(state, segments):
    return any(_overlap(poly, seg) for poly in outline(state) for seg in segments)


class TestWalls(unittest.TestCase):
    def test_outline_from_the_measurements(self):
        body, fork = outline(RobotState(theta=math.pi / 2))     # pointing north
        ys = [y for _, y in body + fork]
        self.assertAlmostEqual(max(ys), G05.front_reach)       # fork tip
        self.assertAlmostEqual(min(ys), -G05.rear_reach)
        self.assertAlmostEqual(max(x for x, _ in body), G05.width / 2)
        self.assertAlmostEqual(max(x for x, _ in fork), G05.fork_width / 2)

    def test_no_contact_in_the_middle_of_a_corridor(self):
        m = corridor()
        s, touched = push_out(RobotState(x=0.20, y=0.60, theta=math.pi / 2), WallIndex(m))
        self.assertFalse(touched)
        self.assertEqual((s.x, s.y), (0.20, 0.60))

    def test_pushed_out_of_a_side_wall(self):
        m = corridor()
        s, touched = push_out(RobotState(x=0.09, y=0.60, theta=math.pi / 2), WallIndex(m))
        self.assertTrue(touched)
        self.assertAlmostEqual(s.x, 0.10, places=6)             # side flush with the wall
        self.assertAlmostEqual(s.y, 0.60, places=9)
        self.assertFalse(overlaps(s, m.wall_segments()))

    def test_driving_into_the_end_wall_stops_there_and_gets_stuck(self):
        # Without the pull: pressed on, it turns ~0.85 deg/s and slides along
        # the wall, so it is not stuck by STUCK_TURN (2 deg in 5 s).
        m, p = corridor(), replace(G05, pull_curve=0.0, pull_curve_per_speed=0.0)
        s, contacts = run(m, RobotState(x=0.20, y=0.50, theta=math.pi / 2),
                          (90, FORWARD, 90, FORWARD), 10.0, p)
        self.assertAlmostEqual(s.y + G05.front_reach, 1.20, places=3)   # fork tip at the wall
        self.assertEqual(contacts.touches, 1)                  # pressed on: still one touch
        self.assertTrue(contacts.stuck)

    def test_slides_along_a_wall(self):
        m = corridor()
        start = RobotState(x=0.11, y=0.30, theta=math.pi / 2 + math.radians(3))  # askew, to the left
        s, contacts = run(m, start, (90, FORWARD, 90, FORWARD), 1.5)
        self.assertGreater(contacts.touches, 0)
        self.assertGreater(s.y - start.y, 0.3)                 # still got along the corridor
        self.assertFalse(contacts.stuck)

    def test_touches_counted_like_a_judge(self):
        c, s = Contacts(), RobotState()
        for t, touching in ((0.0, True), (0.1, True), (0.2, False), (0.5, True),   # one touch
                            (0.6, False), (1.2, True)):                            # gap 0.6 s: two
            c.update(t, s, touching)
        self.assertEqual(c.touches, 2)

    def test_fork_touches_when_turning_off_centre(self):
        # The fork's corners sweep 18.9 cm about the centre (data/README.md).
        turn = (100, BACKWARD, 100, FORWARD)
        _, centred = run(corridor(0.40), RobotState(x=0.20, y=0.60), turn, 3.0)
        _, off = run(corridor(0.40), RobotState(x=0.18, y=0.60), turn, 3.0)   # 2 cm left
        self.assertEqual(centred.touches, 0)
        self.assertGreater(off.touches, 0)

    def test_index_finds_every_wall_that_matters(self):
        rng = random.Random(1)
        for seed in range(20):
            m = mz.generate(5, 4, seed=seed)
            walls, every = WallIndex(m), m.wall_segments()
            for _ in range(50):
                s = RobotState(x=rng.uniform(0, 5 * m.cell), y=rng.uniform(0, 4 * m.cell),
                               theta=rng.uniform(-math.pi, math.pi))
                near = walls.walls_near(s.x, s.y)
                self.assertEqual(overlaps(s, near), overlaps(s, every), f"seed {seed}")

    def test_never_ends_inside_a_wall(self):
        rng = random.Random(2)
        for seed in range(10):
            m = mz.generate(4, 4, seed=seed)
            for _ in range(20):
                c, r = rng.randrange(4), rng.randrange(4)      # start at a cell's centre
                s = RobotState(x=(c + 0.5) * m.cell, y=(r + 0.5) * m.cell,
                               theta=rng.uniform(-math.pi, math.pi))
                cmd = (rng.choice((90, 255)), FORWARD, rng.choice((0, 60, 90, 255)),
                       rng.choice((FORWARD, BACKWARD)))
                s, _ = run(m, s, cmd, 1.0)
                depth = max((math.hypot(*o) for p in outline(s) for seg in m.wall_segments()
                             if (o := _overlap(p, seg))), default=0.0)
                self.assertLess(depth, 1e-6, f"seed {seed}, {cmd}")

if __name__ == "__main__":
    unittest.main()
