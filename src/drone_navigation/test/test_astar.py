"""Tests of A*, Dijkstra, heuristics, neighbourhoods and the factory."""

import math

import numpy as np
import pytest

from drone_navigation.core.grid_map import GridMap
from drone_navigation.core.grid_map import OCCUPIED
from drone_navigation.core.planning.astar import AStarPlanner
from drone_navigation.core.planning.astar import DijkstraPlanner
from drone_navigation.core.planning.factory import ALGORITHM_CODES
from drone_navigation.core.planning.factory import create_planner
from drone_navigation.core.planning.factory import register_algorithm
from drone_navigation.core.planning.heuristics import diagonal
from drone_navigation.core.planning.heuristics import euclidean
from drone_navigation.core.planning.heuristics import get_heuristic
from drone_navigation.core.planning.heuristics import manhattan
from drone_navigation.core.planning.heuristics import zero
from drone_navigation.core.planning.neighborhoods import get_moves
from drone_navigation.core.planning.planning_grid import PlanningGrid


def free_grid(n=20):
    return PlanningGrid.build(GridMap.empty(n, n, 0.1), 0.0)


def test_heuristics_values():
    assert manhattan(0, 0, 3, 4) == 7
    assert diagonal(0, 0, 3, 4) == pytest.approx(4 + (math.sqrt(2) - 1) * 3)
    assert euclidean(0, 0, 3, 4) == pytest.approx(5)
    assert zero(0, 0, 3, 4) == 0
    with pytest.raises(ValueError):
        get_heuristic('chebyshev')


def test_neighbourhoods():
    assert len(get_moves(4)) == 4
    moves = get_moves(8)
    assert len(moves) == 8
    assert sum(m.is_diagonal for m in moves) == 4
    assert all(m.cost == pytest.approx(math.sqrt(2)) for m in moves if m.is_diagonal)
    with pytest.raises(ValueError):
        get_moves(6)


def test_diagonal_path_on_free_grid():
    result = AStarPlanner(8, 'diagonal').plan(free_grid(), (0, 0), (10, 10))
    assert result.success
    assert result.cells[0] == (0, 0) and result.cells[-1] == (10, 10)
    assert result.diagonal_moves == 10 and result.axial_moves == 0
    assert result.cost == pytest.approx(10 * math.sqrt(2))


def test_four_connected_manhattan_path():
    result = AStarPlanner(4, 'manhattan').plan(free_grid(), (0, 0), (3, 5))
    assert result.success
    assert result.diagonal_moves == 0
    assert result.axial_moves == 8
    assert result.cost == pytest.approx(8)


def test_astar_and_dijkstra_same_cost_astar_expands_less():
    data = np.zeros((30, 30), dtype=np.int16)
    data[5:25, 15] = OCCUPIED
    grid = PlanningGrid.build(GridMap(data, 0.1, 0, 0), 0.0)
    astar = AStarPlanner(8, 'diagonal').plan(grid, (15, 2), (15, 28))
    dijkstra = DijkstraPlanner(8).plan(grid, (15, 2), (15, 28))
    assert astar.success and dijkstra.success
    assert astar.cost == pytest.approx(dijkstra.cost)
    assert astar.expanded < dijkstra.expanded


def test_weighted_astar_expands_not_more():
    data = np.zeros((40, 40), dtype=np.int16)
    data[5:35, 20] = OCCUPIED
    grid = PlanningGrid.build(GridMap(data, 0.1, 0, 0), 0.0)
    plain = AStarPlanner(8, 'diagonal', 1.0).plan(grid, (20, 2), (20, 38))
    weighted = AStarPlanner(8, 'diagonal', 1.5).plan(grid, (20, 2), (20, 38))
    assert weighted.expanded <= plain.expanded
    assert weighted.cost >= plain.cost - 1e-9


def test_no_corner_cutting():
    data = np.zeros((3, 3), dtype=np.int16)
    data[0, 1] = OCCUPIED
    data[1, 0] = OCCUPIED
    grid = PlanningGrid.build(GridMap(data, 1.0, 0, 0), 0.0)
    assert not AStarPlanner(8).plan(grid, (0, 0), (1, 1)).success


def test_unreachable_goal_and_invalid_endpoints(wall_map):
    data = np.zeros((10, 10), dtype=np.int16)
    data[:, 5] = OCCUPIED
    grid = PlanningGrid.build(GridMap(data, 0.1, 0, 0), 0.0)
    planner = AStarPlanner(8)
    result = planner.plan(grid, (0, 0), (0, 9))
    assert not result.success and result.reason == 'no path'
    assert planner.plan(grid, (0, 0), (0, 5)).reason == 'goal blocked'
    assert planner.plan(grid, (0, 5), (0, 0)).reason == 'start blocked'
    assert planner.plan(grid, (0, 0), (50, 0)).reason == 'goal outside map'
    assert planner.plan(grid, (-1, 0), (0, 0)).reason == 'start outside map'


def test_unknown_cells_are_avoided_when_costly():
    data = np.zeros((20, 20), dtype=np.int16)
    data[0:10, 5:15] = -1
    grid = PlanningGrid.build(GridMap(data, 0.1, 0, 0), 0.0, unknown_cost=5.0)
    result = AStarPlanner(8).plan(grid, (5, 0), (5, 19))
    assert result.success
    assert all(grid.cost[c] == 1.0 for c in result.cells)


def test_start_equals_goal():
    result = AStarPlanner(8).plan(free_grid(), (3, 3), (3, 3))
    assert result.success and result.cells == [(3, 3)] and result.expanded == 1


def test_negative_weight_rejected():
    with pytest.raises(ValueError):
        AStarPlanner(8, 'diagonal', -1.0)


def test_factory_codes():
    planner_b = create_planner('B')
    assert isinstance(planner_b, AStarPlanner)
    assert (planner_b.connectivity, planner_b.heuristic_name, planner_b.weight) == \
        (8, 'diagonal', 1.0)
    assert create_planner('A').connectivity == 4
    assert create_planner('C').weight == 1.5
    assert isinstance(create_planner('D'), DijkstraPlanner)
    assert set(ALGORITHM_CODES) == {'A', 'B', 'C', 'D'}
    assert 'w=1' in planner_b.describe()
    assert create_planner('D').describe() == 'dijkstra(8)'
    with pytest.raises(ValueError):
        create_planner('bfs')


def test_register_new_algorithm():
    register_algorithm('greedy', lambda c, h, w: AStarPlanner(c, h, 10.0))
    assert create_planner('greedy', 8, 'euclidean').weight == 10.0
