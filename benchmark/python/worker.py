"""Solves one problem for compare.jl.

Usage: python worker.py <astar|networkx> <timeout in seconds> <kind> <data>...
Prints: status, cost, expanded states, median seconds, peak memory in bytes
"""

from __future__ import annotations

import math
import resource
import statistics
import sys
import time
from collections.abc import Callable, Iterable
from dataclasses import dataclass
from operator import getitem
from typing import Any

import networkx
from astar import AStar


class Timeout(Exception):
    pass


@dataclass
class Problem:
    start: Any
    goal: Any
    neighbours: Callable[[Any], Iterable[Any]]
    heuristic: Callable[[Any, Any], int]
    cost: Callable[[Any, Any], int]


def collatz(data: list[int]) -> Problem:
    return Problem(
        start=data[0],
        goal=1,
        neighbours=lambda n: [n // 2, 3 * n + 1] if n % 2 == 0 else [3 * n + 1],
        heuristic=lambda n, goal: math.floor(math.log2(n)),
        cost=lambda n1, n2: 1,
    )


# A board is a bytes object with a byte for each cell, by row

# for each cell, distance of each tile from its goal
DISTANCES = [
    [0] + [abs(cell // 4 - t // 4) + abs(cell % 4 - t % 4) for t in range(15)]
    for cell in range(16)
]
# neighbour cells, with the tiles that they have when they have to be swapped
SWAPS = [
    (cell, other, other + 1, cell + 1)
    for cell in range(12)
    if cell % 4 < 3
    for other in (cell + 4, cell + 1)
]
MOVES = [
    [
        cell
        for cell, valid in (
            (empty - 4, empty >= 4),
            (empty + 4, empty < 12),
            (empty - 1, empty % 4 > 0),
            (empty + 1, empty % 4 < 3),
        )
        if valid
    ]
    for empty in range(16)
]


def puzzle_neighbours(board: bytes) -> list[bytes]:
    empty = board.index(0)
    boards = []
    for cell in MOVES[empty]:
        moved = bytearray(board)
        moved[empty] = moved[cell]
        moved[cell] = 0
        boards.append(bytes(moved))
    return boards


def puzzle_heuristic(board: bytes, goal: bytes) -> int:
    """Manhattan distance, plus 2 for each pair of neighbour tiles that have to be swapped."""
    distance = sum(map(getitem, DISTANCES, board))
    for cell, other, tile, othertile in SWAPS:
        if board[cell] == tile and board[other] == othertile:
            distance += 2
    return distance


def puzzle(data: list[int]) -> Problem:
    return Problem(
        start=bytes(data),
        goal=bytes([*range(1, 16), 0]),
        neighbours=puzzle_neighbours,
        heuristic=puzzle_heuristic,
        cost=lambda b1, b2: 1,
    )


def dense_graph(data: list[int]) -> Problem:
    """The weights are the same as in densegraph.jl."""
    n, goal = data
    weights = [[0] * (n + 1) for _ in range(n + 1)]
    x = 1
    for i in range(1, n + 1):
        for j in range(i + 1, n + 1):
            x = x * 48271 % 2147483647
            weights[i][j] = weights[j][i] = 1 + x % 1000000
    nodes = range(1, n + 1)
    return Problem(
        start=1,
        goal=goal,
        neighbours=lambda i: nodes,
        heuristic=lambda i, goal: 0,
        cost=lambda i, j: weights[i][j],
    )


def squares_graph(data: list[int]) -> Problem:
    n = data[0]
    nodes = range(1, n + 1)
    return Problem(
        start=1,
        goal=n,
        neighbours=lambda i: nodes,
        heuristic=lambda i, goal: 0,
        cost=lambda i, j: (i - j) ** 2,
    )


PROBLEMS = {
    "collatz": collatz,
    "15puzzle": puzzle,
    "densegraph": dense_graph,
    "squaresgraph": squares_graph,
}


def path_cost(problem: Problem, path: Iterable[Any]) -> int:
    path = list(path)
    return sum(map(problem.cost, path, path[1:]))


def astar_solver(problem: Problem) -> Callable[[float], tuple[str, int, int]]:
    class Solver(AStar):
        # assigned directly, to avoid an additional call for each state
        heuristic_cost_estimate = staticmethod(problem.heuristic)
        distance_between = staticmethod(problem.cost)

        def neighbors(self, node):
            # the library has no timeout
            if time.perf_counter() > self.deadline:
                raise Timeout
            self.expanded += 1
            return problem.neighbours(node)

    solver = Solver()

    def solve(timeout: float) -> tuple[str, int, int]:
        solver.expanded = 0
        solver.deadline = time.perf_counter() + timeout
        try:
            path = solver.astar(problem.start, problem.goal)
        except Timeout:
            return "timeout", 0, solver.expanded
        if path is None:
            return "nopath", 0, solver.expanded
        return "success", path_cost(problem, path), solver.expanded

    return solve


def networkx_solver(problem: Problem) -> Callable[[float], tuple[str, int, int]]:
    """Only for the dense graphs, since networkx needs the whole graph in memory.

    It has no timeout and doesn't tell how many states it expands (0 is returned).
    """
    graph = networkx.Graph()
    nodes = problem.neighbours(problem.start)
    graph.add_weighted_edges_from(
        (i, j, problem.cost(i, j)) for i in nodes for j in nodes if i < j
    )

    def solve(timeout: float) -> tuple[str, int, int]:
        path = networkx.astar_path(graph, problem.start, problem.goal)
        return "success", path_cost(problem, path), 0

    return solve


SOLVERS = {"astar": astar_solver, "networkx": networkx_solver}


def main() -> None:
    library, timeout, kind, *data = sys.argv[1:]
    timeout = float(timeout)
    solve = SOLVERS[library](PROBLEMS[kind]([int(value) for value in data]))

    solve(min(timeout, 1))
    times = []
    while sum(times) < 2:
        start = time.perf_counter()
        status, cost, expanded = solve(timeout)
        times.append(time.perf_counter() - start)

    memory = resource.getrusage(resource.RUSAGE_SELF).ru_maxrss
    if sys.platform != "darwin":
        memory *= 1024  # only macOS uses bytes
    print(status, cost, expanded, statistics.median(times), memory)


if __name__ == "__main__":
    main()
