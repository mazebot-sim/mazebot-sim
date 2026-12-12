import unittest

from mazesim import maze as mz


class TestMaze(unittest.TestCase):
    def test_follows_track_rules_over_many_seeds(self):
        for seed in range(300):
            m = mz.generate(6, 4, seed=seed)
            self.assertEqual(mz.check_rules(m), [], f"seed {seed}")

    def test_same_seed_same_maze(self):
        a, b = mz.generate(5, 5, seed=7), mz.generate(5, 5, seed=7)
        self.assertEqual(a.open, b.open)
        self.assertEqual(a.goal, b.goal)

    def test_check_rules_catches_a_loop(self):
        m = mz.generate(4, 4, seed=1)
        # Open one more closed side between two used cells: makes a loop.
        reach = mz.distances(m, m.entrance)
        for (c, r), dirs in m.open.items():
            if (c, r) in reach and (c + 1, r) in reach and mz.E not in dirs:
                dirs.add(mz.E)
                m.open[(c + 1, r)].add(mz.W)
                break
        self.assertTrue(any("not a tree" in p for p in mz.check_rules(m)))

    def test_no_u_over_one_cell(self):
        """Two turns the same way in neighbouring cells: the firmware blanks
        the side it turned towards for 50 cm and would miss the second."""
        u = mz.from_paths([[(0, 0), (0, 1), (1, 1), (1, 0)]])
        self.assertTrue(any("U over one cell" in p for p in mz.check_rules(u)))
        s = mz.from_paths([[(0, 0), (0, 1), (1, 1), (1, 2)]])     # right, then left
        self.assertEqual(mz.check_rules(s), [])

    def test_entrance_leads_straight_in(self):
        for seed in range(50):
            m = mz.generate(5, 4, seed=seed)
            self.assertEqual(m.open[m.entrance], {mz.N, mz.S})

    def test_most_cells_used(self):
        used = [sum(m.degree(c) > 0 for c in m.open) for m in (mz.generate(6, 4, seed=s) for s in range(100))]
        self.assertGreater(sum(used) / len(used), 0.7 * 24)

    def test_walls_and_entrance(self):
        m = mz.generate(3, 3, seed=3)
        segs = m.wall_segments()
        self.assertTrue(segs)
        x0 = m.entrance[0] * m.cell
        entrance_side = ((x0, 0.0), (x0 + m.cell, 0.0))
        self.assertNotIn(entrance_side, segs)       # the way in is open
        # The entrance's side walls go on outside the maze, room to start behind the line.
        self.assertIn(((x0 + m.cell, 0.0), (x0 + m.cell, -mz.ENTRANCE_STUB)), segs)
        self.assertIn(((x0, 0.0), (x0, -mz.ENTRANCE_STUB)), segs)

    def test_corridor_width_is_random_within_the_rules(self):
        widths = {mz.generate(4, 4, seed=s).cell for s in range(50)}
        self.assertGreater(len(widths), 40)
        self.assertTrue(all(mz.WIDTH_MIN <= w <= mz.WIDTH_MAX for w in widths))
        self.assertEqual(mz.generate(4, 4, seed=5).cell, mz.generate(4, 4, seed=5).cell)
        self.assertEqual(mz.generate(4, 4, seed=5, width=0.40).cell, 0.40)

    def test_width_does_not_change_the_layout(self):
        a, b = mz.generate(5, 4, seed=9), mz.generate(5, 4, seed=9, width=0.38)
        self.assertEqual(a.open, b.open)
        self.assertEqual(a.goal, b.goal)

    def test_object_at_the_goal(self):
        for seed in range(30):
            m = mz.generate(5, 4, seed=seed)
            (d,) = m.open[m.goal]
            ox, oy = m.object_position()
            c, r = m.goal
            x0, y0, x1, y1 = c * m.cell, r * m.cell, (c + 1) * m.cell, (r + 1) * m.cell
            end = {mz.N: y0 - oy, mz.S: oy - y1, mz.E: x0 - ox, mz.W: ox - x1}[d]
            self.assertAlmostEqual(-end, mz.OBJECT_FROM_END, places=9, msg=f"seed {seed}")
            across = (ox - (x0 + x1) / 2) if d in (mz.N, mz.S) else (oy - (y0 + y1) / 2)
            self.assertAlmostEqual(across, 0.0, places=9)   # centred between the side walls

    def test_tape(self):
        m = mz.generate(5, 4, seed=2, width=0.40)
        line, bar, stem = m.tape()
        # The start/finish line: 8 cm across the entrance's middle, inside the maze.
        cx = (m.entrance[0] + 0.5) * m.cell
        self.assertAlmostEqual(line[2] - line[0], mz.START_LINE_LENGTH)
        self.assertAlmostEqual((line[0] + line[2]) / 2, cx)
        self.assertAlmostEqual(line[1], 0.0)
        # The T: bar 8 cm across, its near edge 5 cm from the object's edge, stem behind it.
        (d,) = m.open[m.goal]
        ox, oy = m.object_position()
        ux, uy = mz.STEP[mz.OPPOSITE[d]]                    # towards the end wall

        def along(rect):                                    # extent along ux, uy, from the object
            a = (rect[0] - ox) * ux + (rect[1] - oy) * uy
            b = (rect[2] - ox) * ux + (rect[3] - oy) * uy
            return sorted((a, b))

        self.assertAlmostEqual(along(bar)[1], -(mz.OBJECT_SIZE / 2 + mz.T_TO_OBJECT))
        self.assertAlmostEqual(along(stem)[1], along(bar)[0])
        across = (bar[2] - bar[0]) if ux == 0 else (bar[3] - bar[1])
        self.assertAlmostEqual(across, mz.T_BAR_WIDTH)
        # All of the T is inside the goal cell.
        c, r = m.goal
        for x0, y0, x1, y1 in (bar, stem):
            self.assertTrue(c * m.cell <= x0 < x1 <= (c + 1) * m.cell)
            self.assertTrue(r * m.cell <= y0 < y1 <= (r + 1) * m.cell)


if __name__ == "__main__":
    unittest.main()
