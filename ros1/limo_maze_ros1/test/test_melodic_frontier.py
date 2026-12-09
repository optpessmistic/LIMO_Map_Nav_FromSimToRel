from __future__ import division

import math
import os
import sys
import unittest

sys.path.insert(0, os.path.join(os.path.dirname(__file__), '..', 'src'))
from limo_maze_ros1.frontier import Grid, choose_frontier


def from_rows(rows, angle=0.0):
    values = {'#': 100, '.': 0, '?': -1, '~': 42}
    return Grid(len(rows[0]), len(rows), 0.1, (1.0, -2.0, angle),
                [values[c] for row in rows for c in row])


class Frontiers(unittest.TestCase):
    def test_closed_walled_room_has_no_frontiers(self):
        grid = from_rows(['#'*14]+['#'+'.'*12+'#']*12+['#'*14])
        decision, stats, goal = choose_frontier(grid, grid.world((5, 5)), [])
        self.assertEqual(decision, 'closed')
        self.assertEqual(stats['free_cells'], 144)
        self.assertIsNone(goal)

    def test_open_door_chooses_safe_goal_within_observed_area(self):
        grid = from_rows(['#'*15]+['#'+'.'*9+'?'*5]*12+['#'*15], math.pi/2)
        start = grid.world((3, 5))
        decision, _, goal = choose_frontier(grid, start, [], radius=.15)
        self.assertEqual(decision, 'goal')
        px, py = grid.cell(goal[:2])
        self.assertLessEqual(px, 7)
        self.assertGreaterEqual(py, 2)
        self.assertEqual(grid.cell(goal[3:])[0], 9)
        anchor = grid.world((9, py))
        self.assertAlmostEqual(goal[2], math.atan2(goal[4]-goal[1], goal[3]-goal[0]))
        self.assertAlmostEqual(anchor[1], goal[4])

    def test_current_heading_prefers_forward_corridor_in_rotated_map(self):
        grid = from_rows(['#'*23] + ['?' + '.'*21 + '?']*9 + ['#'*23], .42)
        start = grid.world((11, 5))
        for direction in (1, -1):
            heading = .42 if direction == 1 else .42 - math.pi
            decision, _, goal = choose_frontier(grid, start, [], radius=.14, heading=heading)
            self.assertEqual(decision, 'goal')
            self.assertGreater((grid.cell(goal[:2])[0]-11)*direction, 0)
            self.assertGreater(math.cos(goal[2]-heading), .99)

    def test_single_frontier_behind_is_still_reachable(self):
        grid = from_rows(['#'*17] + ['?' + '.'*15 + '#']*9 + ['#'*17])
        decision, _, goal = choose_frontier(grid, grid.world((11, 5)), [], heading=0)
        self.assertEqual(decision, 'goal')
        self.assertEqual(grid.cell(goal[3:])[0], 1)
        self.assertAlmostEqual(abs(goal[2]), math.pi)

    def test_too_narrow_new_corridor_is_incomplete(self):
        grid = from_rows(['#'*22] + ['#' + '.'*8 + '#'*13]*4
                         + ['#'+'.'*16+'?'+'#'*4]
                         + ['#'+'.'*8+'#'*13]*5 + ['#'*22])
        status, stats, goal = choose_frontier(grid, grid.world((4, 4)), [], radius=.16)
        self.assertEqual(status, 'frontiers_without_new_safe_goal')
        self.assertEqual(stats['frontier_cells'], 1)
        self.assertIsNone(goal)

    def test_current_map_edge_and_ambiguous_cells_remain_frontiers(self):
        for endings in ('~', ''):
            row = '#'+'.'*15+endings
            grid = from_rows(['#'*len(row)]+[row]*12+['#'*len(row)])
            status, stats, _ = choose_frontier(grid, grid.world((4, 5)), [])
            self.assertNotEqual(status, 'closed')
            self.assertEqual(stats['frontier_cells'], 12)

    def test_attempted_frontiers_never_count_as_closed(self):
        grid = from_rows(['#'*15]+['#'+'.'*9+'?'*5]*12+['#'*15])
        history = [grid.world((9, y)) for y in range(1, 13)]
        status, stats, _ = choose_frontier(grid, grid.world((4, 5)), history)
        self.assertEqual(status, 'frontiers_without_new_safe_goal')
        self.assertEqual(stats['frontier_cells'], 12)

    def test_corner_obstacle_excludes_diagonally_overlapping_footprint(self):
        grid = from_rows(['#'*10]+['#'+'.'*8+'#']*3+['#...#....#']+
                         ['#'+'.'*8+'#']*4+['#'*10])
        status, _, _ = choose_frontier(grid, grid.world((5,5)), [], radius=.12)
        self.assertEqual(status, 'base_footprint_not_clear')
        self.assertFalse(grid.line_free((3, 4), (4, 3)))

    def test_planning_budget_is_not_completion(self):
        grid = from_rows(['#'*16]+['#'+'.'*14+'#']*14+['#'*16])
        status, _, _ = choose_frontier(grid, grid.world((4,5)), [], max_cells=20)
        self.assertEqual(status, 'planning_cell_budget')

    def test_large_unknown_rectangle_not_enumerated(self):
        class Sparse(object):
            def __len__(self):
                return 16000000

            def __getitem__(self, index):
                y, x = divmod(index, 4000)
                if 2000 <= x < 2010 and 2000 <= y < 2010:
                    return 0
                return 100 if 1999 <= x <= 2010 and 1999 <= y <= 2010 else -1
        grid = Grid(4000, 4000, .05, (0, 0, 0), Sparse())
        status, stats, _ = choose_frontier(grid, grid.world((2005, 2005)), [], radius=.12)
        self.assertEqual(status, 'closed')
        self.assertEqual(stats['free_cells'], 100)


if __name__ == '__main__':
    unittest.main()
