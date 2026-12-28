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
from itertools import permutations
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


def line_cost(
    goal_of: Callable[[int], tuple[int, int]], line: int, tiles: Iterable[int]
) -> int:
    """Moves needed along a row or a column with these 4 tiles.

    It is the distance of each tile from its goal position in that direction, plus 2 for each tile
    that has to leave the line to let the others pass. `goal_of(tile)` returns the goal line of a
    tile and its goal position in that line.
    """
    distance = 0
    # for each tile that is already in its goal line: goal position, and how many can stay up to
    # there, itself included
    ordered: list[tuple[int, int]] = []
    for i, tile in enumerate(tiles):
        if tile == 0:
            continue
        goal_line, goal = goal_of(tile)
        distance += abs(i - goal)
        if goal_line == line:
            stay = 1 + max((n for other, n in ordered if other < goal), default=0)
            ordered.append((goal, stay))
    return distance + 2 * (len(ordered) - max((n for _, n in ordered), default=0))


def make_puzzle_heuristic() -> Callable[[bytes, bytes], int]:
    """Manhattan distance, plus 2 for each tile that has to leave its goal row or column to let
    others pass (linear conflict).

    The costs of all the possible lines are computed once. Slices of the board are the keys,
    because in Python they are faster than packing the tiles in a number.
    """
    lines = [bytes(tiles) for tiles in permutations(range(16), 4)]
    row0, row1, row2, row3 = (
        {tiles: line_cost(lambda t: divmod(t - 1, 4), line, tiles) for tiles in lines}
        for line in range(4)
    )
    col0, col1, col2, col3 = (
        {tiles: line_cost(lambda t: divmod(t - 1, 4)[::-1], line, tiles) for tiles in lines}
        for line in range(4)
    )

    def heuristic(board: bytes, goal: bytes) -> int:
        return (
            row0[board[:4]]
            + row1[board[4:8]]
            + row2[board[8:12]]
            + row3[board[12:]]
            + col0[board[::4]]
            + col1[board[1::4]]
            + col2[board[2::4]]
            + col3[board[3::4]]
        )

    return heuristic


def puzzle(data: list[int]) -> Problem:
    return Problem(
        start=bytes(data),
        goal=bytes([*range(1, 16), 0]),
        neighbours=puzzle_neighbours,
        heuristic=make_puzzle_heuristic(),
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
