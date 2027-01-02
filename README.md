# AStarSearch.jl

<picture>
  <source media="(prefers-color-scheme: dark)" srcset="docs/src/assets/logo-dark.svg">
  <img src="docs/src/assets/logo.svg" alt="AStarSearch.jl logo" width="150" align="right">
</picture>

[![Build Status](https://github.com/PaoloSarti/AStarSearch.jl/workflows/CI/badge.svg)](https://github.com/PaoloSarti/AStarSearch.jl/actions?query=workflow%3ACI+branch%3Amain)
[![codecov](https://codecov.io/gh/PaoloSarti/AStarSearch.jl/branch/main/graph/badge.svg?token=So4UrAd64G)](https://codecov.io/gh/PaoloSarti/AStarSearch.jl)
[![Aqua QA](https://raw.githubusercontent.com/JuliaTesting/Aqua.jl/master/badge.svg)](https://github.com/JuliaTesting/Aqua.jl)
[![Documentation](https://img.shields.io/badge/docs-stable-blue.svg)](https://paolosarti.github.io/AStarSearch.jl)

A collection of [state space search](https://en.wikipedia.org/wiki/State_space_search) algorithms in Julia, with [A\*](https://en.wikipedia.org/wiki/A*_search_algorithm) and its variants at the centre: weighted, anytime, parallel, memory-bounded, iterative deepening and bidirectional. The goal of the project is to bring state-of-the-art search research to Julia, behind one simple interface.

You describe the problem with a function that returns the neighbours of a state, and optionally a heuristic and a cost. The states can be of any type and are generated during the search, so the state space can be far too large to fit in memory, or even infinite.

## Installation

In the Julia Pkg REPL, type: `add AStarSearch`

It requires at least Julia 1.10, and has no dependencies.

## Quick Start

How many moves does a knight need to go from a square to another one, on an infinite chessboard?

```julia
using AStarSearch

const MOVES = [(1, 2), (2, 1), (2, -1), (1, -2), (-1, -2), (-2, -1), (-2, 1), (-1, 2)]

# the squares that can be reached with a move
neighbours((x, y)) = [(x + dx, y + dy) for (dx, dy) in MOVES]

# an estimate of the remaining moves: each one covers at most 2 squares in a direction, and 3 in total
function heuristic((x, y), (goalx, goaly))
  dx, dy = abs(goalx - x), abs(goaly - y)
  return max(cld(dx, 2), cld(dy, 2), cld(dx + dy, 3))
end

result = astar(neighbours, (0, 0), (20, 13); heuristic)
result.status # :success
result.cost   # 11
result.path   # the squares from (0, 0) to (20, 13)
```

By default each move costs 1: use the `cost` argument to change it, and `isgoal` if the goal is a condition instead of a state. [Defining a Problem](https://paolosarti.github.io/AStarSearch.jl/dev/problem/) explains all the arguments and the result.

This problem is also ready to use in the [puzzles package](#examples), as `Knight((0, 0), (20, 13))`.

> [!IMPORTANT]
> The search recognizes the states that it has already found with `==` and `hash`, like a `Dict`. Numbers, strings, tuples and arrays work as they are, but **if your state is a struct that contains an array, or a mutable one, define both `==` and `hash` for it**. Otherwise the same states are explored again and again, and the search might never end. See [Choosing the State](https://paolosarti.github.io/AStarSearch.jl/dev/problem/#Choosing-the-State).

## Speed

These are the states that `astar` expands in a second in the [examples](#examples), and the ones of `parallel_idastar` with 4 threads, on a virtual machine with a 2.3 GHz Intel Xeon:

<img src="docs/src/assets/speed.png" alt="States expanded in a second: from 1 to 3 million with astar for the knight, the maze, the 15 puzzle and the Tower of Hanoi, and up to 18 million with parallel_idastar" width="700">

They are orders of magnitude: [the documentation](https://paolosarti.github.io/AStarSearch.jl/dev/speed/) has the numbers, and how many states each puzzle needs.

You write the problem as plain Julia functions on your own types, and they are compiled together with the search, so there is no need to move the hot parts to another language. For example, this is the time to find the best solution of a 15 puzzle that needs 46 moves:

| AStarSearch.jl | ngraph.path (Node) | a-star (Node) | astar (Python) |
|:-------------- |:------------------ |:------------- |:-------------- |
| 0.06 s         | 1.2 s              | > 30 s        | 6.4 s          |

See the [full comparison](https://paolosarti.github.io/AStarSearch.jl/dev/comparison/), that includes how it was measured and where the others are faster, and [how to represent the states compactly](https://paolosarti.github.io/AStarSearch.jl/dev/examples/15puzzle/).

## Which Algorithm to Use

Start with `astar`. It finds the best path, with or without a heuristic, and with any cost. Try another algorithm if it isn't enough:

| If...                                                           | Try                                                        | Path found                                                           |
|:----------------------------------------------------------------|:-----------------------------------------------------------|:---------------------------------------------------------------------|
| `astar` is too slow, and a good path is enough                  | `astar` with a `weight` greater than 1                     | At most `weight` times the best cost                                 |
| The time is limited, and any path is better than none           | `anytime_astar`                                            | The best one found in time, and how far from the best cost it can be |
| `astar` is too slow, and you need the best path                 | A stronger heuristic, for example with a `PatternDatabase` | The best one                                                         |
| The heuristic is weak or missing, and the goal is a known state | `bidirectional_astar`                                      | The best one                                                         |
| There are more cores to use                                     | `parallel_astar`                                           | The best one                                                         |
| `astar` runs out of memory                                      | `memory_bounded_astar`                                     | The best one, storing at most `maxstates` states                     |
| The same, and there is time and space on the disk               | `disk_astar`                                               | The best one, with a limit on the memory                             |
| There is memory only for the current path                       | `idastar`, or `parallel_idastar` with more cores           | The best one, but it's usually slower                                |
| All the moves cost the same, and there is no heuristic          | `breadthfirst`                                             | One with the fewest steps                                            |
| The same, but `breadthfirst` runs out of memory                 | `iterative_deepening` with `enable_closedset = false`      | One with the fewest steps, but it's slower                           |
| Any path is fine, no matter how long                            | `depthfirst`                                               | The first one found                                                  |

"The best one" needs an optimistic heuristic, that is never more than the real cost, and for some algorithms also a [consistent one](https://paolosarti.github.io/AStarSearch.jl/dev/heuristics/).

This is how four of them look for the same path around some walls. The darker states are explored later:

<img src="docs/src/assets/searches.gif" alt="Four searches on a grid: breadthfirst explores nearly everything, astar much less, and with a weight even less" width="700">

All of them take the same arguments, so you can change algorithm without rewriting the problem. [Choosing an Algorithm](https://paolosarti.github.io/AStarSearch.jl/dev/algorithms/) explains how each one works, when it is a good or a bad fit, how fast it is and the few differences in the arguments. The [to-do list](TODO.md) has the algorithms that could come next.

## Heuristics

A strong heuristic often makes more difference than the algorithm. `PatternDatabase` computes one from a simplified version of the problem, for example a puzzle where only some of the pieces matter: it is a table with the exact costs, that is filled once and then used as an estimate for the complete problem. See [how to make one](https://paolosarti.github.io/AStarSearch.jl/dev/heuristics/#Heuristics-from-Pattern-Databases).

## Examples

Each example has a page in the documentation, that explains how to represent the state and how to find a heuristic:

| Example                                                                                          | What it shows                                                       |
|:-------------------------------------------------------------------------------------------------|:--------------------------------------------------------------------|
| [Knight moves](https://paolosarti.github.io/AStarSearch.jl/dev/examples/knight/)                 | The quick start: an infinite space, searched only where needed      |
| [Maze](https://paolosarti.github.io/AStarSearch.jl/dev/examples/maze/)                           | A grid with walls, and the Manhattan distance                       |
| [15 puzzle](https://paolosarti.github.io/AStarSearch.jl/dev/examples/15puzzle/)                  | How to make a search faster, and how the variants of A* compare     |
| [24 puzzle](https://paolosarti.github.io/AStarSearch.jl/dev/examples/24puzzle/)                  | Pattern databases that can be added                                 |
| [Rubik's Cube](https://paolosarti.github.io/AStarSearch.jl/dev/examples/rubik/)                  | Pattern databases that can't be added, and work for any goal        |
| [Torus puzzle](https://paolosarti.github.io/AStarSearch.jl/dev/examples/torus/)                  | Pattern databases where a move is shared by more pieces             |
| [Pancake sorting](https://paolosarti.github.io/AStarSearch.jl/dev/examples/pancake/)             | Moves with different costs, and a limited time                      |
| [Tower of Hanoi](https://paolosarti.github.io/AStarSearch.jl/dev/examples/hanoi/) with four pegs | Many paths to the same states, and the bidirectional search         |
| [Sokoban](https://paolosarti.github.io/AStarSearch.jl/dev/examples/sokoban/)                     | Moves that can't be undone, and how to find the dead ends early     |
| [Sequence alignment](https://paolosarti.github.io/AStarSearch.jl/dev/examples/alignment/)        | Many different costs, and a heuristic from exact smaller problems   |
| [Path smoothing](https://paolosarti.github.io/AStarSearch.jl/dev/examples/smoothing/)            | A path on a grid, improved by an optimizer in a continuous space    |
| [Parking a car](https://paolosarti.github.io/AStarSearch.jl/dev/examples/parking/)               | Continuous positions, put in bins by the `key` as in Hybrid A\*      |
| [Planning](https://paolosarti.github.io/AStarSearch.jl/dev/examples/planning/)                   | Facts and actions, and a heuristic that is computed from them       |

They are all in a package of their own, [AStarSearchPuzzles](https://paolosarti.github.io/AStarSearch.jl/dev/puzzles/), where `solve(Hanoi(8), idastar)` is enough to try them.

For grids, maps, graphs in memory or planning languages, see the [related packages](https://paolosarti.github.io/AStarSearch.jl/dev/related/).

## References

These are the papers behind each algorithm. The [documentation](https://paolosarti.github.io/AStarSearch.jl/dev/references/) has the full citations, and explains where the implementation is different from them.

| Algorithm            | Papers                                                                                                                                                                                                                        |
|:---------------------|:------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------|
| A\*                  | [Hart et al. (1968)](https://doi.org/10.1109/TSSC.1968.300136)                                                                                                                                                                |
| Weighted A\*         | [Pohl (1970)](https://doi.org/10.1016/0004-3702%2870%2990007-X), [Likhachev et al. (2003)](https://proceedings.neurips.cc/paper/2003/hash/ee8fe9093fbbb687bef15a38facc44d2-Abstract.html)                                     |
| Parallel A\*         | [Kishimoto et al. (2013)](https://doi.org/10.1016/j.artint.2012.10.007), [Burns et al. (2010)](https://doi.org/10.1613/jair.3094)                                                                                             |
| A\* on the disk      | [Hatem et al. (2018)](https://doi.org/10.1613/jair.1.11209)                                                                                                                                                                   |
| IDA\*                | [Korf (1985)](https://doi.org/10.1016/0004-3702%2885%2990084-0), [Reinefeld and Marsland (1994)](https://doi.org/10.1109/34.297950)                                                                                           |
| Parallel IDA\*       | [Rao et al. (1987)](https://cdn.aaai.org/AAAI/1987/AAAI87-032.pdf)                                                                                                                                                            |
| Memory-bounded A\*   | [Bu and Korf (2019)](https://doi.org/10.24963/ijcai.2019/168)                                                                                                                                                                 |
| Anytime A\*          | [Likhachev et al. (2003)](https://proceedings.neurips.cc/paper/2003/hash/ee8fe9093fbbb687bef15a38facc44d2-Abstract.html), [Hansen and Zhou (2007)](https://doi.org/10.1613/jair.2096)                                         |
| Bidirectional A\*    | Sadhukhan (2013), [Sewell and Jacobson (2021)](https://doi.org/10.1016/j.artint.2020.103405), [Ikeda et al. (1994)](https://doi.org/10.1109/VNIS.1994.396824), [Kwa (1989)](https://doi.org/10.1016/0004-3702%2889%2990069-6) |
| Pattern databases    | [Culberson and Schaeffer (1998)](https://doi.org/10.1111/0824-7935.00065), [Korf (1997)](https://cdn.aaai.org/AAAI/1997/AAAI97-109.pdf), [Korf and Felner (2002)](https://doi.org/10.1016/S0004-3702%2801%2900092-3), [Felner et al. (2004)](https://doi.org/10.1613/jair.1480) |
| Breadth first search | Moore (1959)                                                                                                                                                                                                                  |
| Depth first search   | [Tarjan (1972)](https://doi.org/10.1137/0201010)                                                                                                                                                                              |
| Iterative deepening  | [Korf (1985)](https://doi.org/10.1016/0004-3702%2885%2990084-0)                                                                                                                                                               |

## Development

The repository has [pre-commit](https://pre-commit.com) hooks. They need `julia` on your `PATH`, and have to be enabled once per clone:

```
pip install pre-commit
pre-commit install
```

Every commit then:

  - runs the tests, which also format the Julia files, and checks that they cover 100% of `src`
  - rebuilds the documentation in `docs/build`, if the commit touches `src`, `docs` or `Project.toml`. The build fails on broken references, failing doctests and docstrings missing from the manual

If the formatter changes some files the commit stops: `git add` them and commit again. To run every hook by hand use `pre-commit run --all-files`.

## Changelog

See [CHANGELOG.md](CHANGELOG.md) for a list of notable changes across versions.
