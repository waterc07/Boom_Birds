"""ctypes checks for the 2D EGO adapter. Uses a temporary build unless BB_EGO_ASTAR is set."""
from collections import deque
from concurrent.futures import ThreadPoolExecutor
import ctypes as c
import os
from pathlib import Path
import random
import subprocess

import pytest


@pytest.fixture(scope="module")
def search(tmp_path_factory):
    path = os.getenv("BB_EGO_ASTAR")
    if not path:
        if not Path("/opt/ros/jazzy/lib/librclcpp.so").is_file():
            pytest.skip("needs ROS 2 Jazzy")
        folder = tmp_path_factory.mktemp("ego")
        subprocess.run(["bash", Path(__file__).with_name("build.sh"), folder], check=True)
        path = folder/"astar.so"
    func = c.CDLL(str(path)).bb_search
    func.argtypes = [c.POINTER(c.c_uint8), *([c.c_int]*5), c.POINTER(c.c_int), c.c_int]
    func.restype = c.c_int
    return func


def solve(fn, grid, start, goal, capacity=None):
    n = len(grid)
    if capacity is None:
        capacity = n*n
    blocked = (c.c_uint8 * (n*n))(*(v for row in grid for v in row))
    buffer = (c.c_int * (2*capacity+2))(*([-1]*(2*capacity+2)))
    result = fn(blocked, n, *start, *goal, buffer, capacity)
    assert result <= capacity
    size = 2*max(0, result)
    assert buffer[size:] == [-1]*(len(buffer)-size)
    if result < 1:
        return result
    path = list(zip(buffer[:size:2], buffer[1:size:2]))
    assert path[0] == start and path[-1] == goal
    assert len(set(path)) == len(path)
    for x, y in path:
        assert 0 <= x < n and 0 <= y < n and not grid[y][x]
    for (x, y), (u, v) in zip(path, path[1:]):
        assert max(abs(x-u), abs(y-v)) == 1
    return path


@pytest.mark.parametrize("start,goal", [((1, 1), (100, 2)), ((0, 0), (99, 99)),
                                       ((100, 100), (0, 0)), ((0, 1), (99, 1))])
def test_mixed_parities_and_far_edge(search, start, goal):
    grid = [[int(x == 50 and y < 100) for x in range(101)] for y in range(101)]
    assert (50, 100) in solve(search, grid, start, goal)
    grid[100][50] = 1
    assert solve(search, grid, start, goal) == -4
    grid[100][50] = 0
    assert (50, 0) in solve(search, grid[::-1], goal, start)


def test_bounds_capacity_and_reuse(search):
    grid = [[0]*5 for _ in range(5)]
    assert solve(search, grid, (0, 0), (4, 4), 4) == -5
    assert len(solve(search, grid, (0, 0), (4, 4), 5)) == 5
    assert solve(search, grid, (-1, 0), (4, 4)) == -1
    assert solve(search, grid, (0, 0), (4, 5)) == -1
    assert solve(search, grid, (0, 0), (4, 4), 0) == -1
    grid[1][3] = 1
    assert solve(search, grid, (3, 1), (4, 4)) == -2
    assert solve(search, grid, (4, 4), (3, 1)) == -2
    assert solve(search, grid, (3, 1), (3, 1)) == -2
    assert solve(search, [[0]], (0, 0), (0, 0)) == [(0, 0)]
    cell, out = (c.c_uint8*1)(), (c.c_int*2)()
    assert search(None, 1, 0, 0, 0, 0, out, 1) == -1
    assert search(cell, 1, 0, 0, 0, 0, None, 1) == -1
    for n in (0, -1, 100, 103):
        assert search(cell, n, 0, 0, 0, 0, out, 1) == -1


def reachable(grid, start, goal):
    seen, queue = {start}, deque([start])
    n = len(grid)
    while queue:
        x, y = queue.popleft()
        if (x, y) == goal:
            return True
        for u in range(max(0, x-1), min(x+2, n)):
            for v in range(max(0, y-1), min(y+2, n)):
                if not grid[v][u] and (u, v) not in seen:
                    queue.append((u, v))
                    seen.add((u, v))
    return False


def test_concurrent_random_grids_against_eight_neighbor_bfs(search):
    def compare(seed):
        rng = random.Random(seed)
        n = 15
        grid = [[int(rng.random() < .44) for _ in range(n)] for _ in range(n)]
        start, goal = (rng.randrange(n), 0), (rng.randrange(n), n-1)
        grid[0][start[0]] = grid[-1][goal[0]] = 0
        result = solve(search, grid, start, goal)
        assert result == -4 or isinstance(result, list)
        assert isinstance(result, list) == reachable(grid, start, goal)
    with ThreadPoolExecutor(max_workers=4) as pool:
        list(pool.map(compare, range(160)))
