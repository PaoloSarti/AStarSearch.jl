# AStarSearch.jl

[![Build Status](https://github.com/PaoloSarti/AStarSearch.jl/workflows/CI/badge.svg)](https://github.com/PaoloSarti/AStarSearch.jl/actions?query=workflow%3ACI+branch%3Amain)
[![codecov](https://codecov.io/gh/PaoloSarti/AStarSearch.jl/branch/main/graph/badge.svg?token=So4UrAd64G)](https://codecov.io/gh/PaoloSarti/AStarSearch.jl)
[![Aqua QA](https://raw.githubusercontent.com/JuliaTesting/Aqua.jl/master/badge.svg)](https://github.com/JuliaTesting/Aqua.jl)
[![Documentation](https://img.shields.io/badge/docs-stable-blue.svg)](https://paolosarti.github.io/AStarSearch.jl)

[A* Algorithm](https://en.wikipedia.org/wiki/A*_search_algorithm) in Julia. Other [State Space Search](https://en.wikipedia.org/wiki/State_space_search) algorithms are also implemented as a baseline.

This package exports the `astar` function that provides a generic implementation of the algorithm.
The type of the state is totally unrestricted, just provide the functions that give neighbour states and optionally an heuristic given a state and the goal and the algorithm will find the best path.

If `astar` needs too much memory, `idastar` finds paths with the same cost using very little of it, but it's slower. If there isn't enough time to find the best path, `anytime_astar` quickly finds one, and improves it until the time is over. If the goal is a known state and there isn't a good heuristic, `bidirectional_astar` searches from both sides and can be much faster.

Other implemented and exported functions to explore your state space are also exported: `depthfirst`, `breadthfirst`, `iterative_deepening`. These other functions are intended to be almost a transparent drop in replacement for the `astar` function, but they won't be able to use the heuristic.

### Why Julia?

You write the problem as plain Julia functions on your own types, and they are compiled together with the search, so there is no need to move the hot parts to another language. For example, this is the time to find the best solution of a 15 puzzle that needs 46 moves:

| AStarSearch.jl | ngraph.path (Node) | a-star (Node) | astar (Python) |
|:-------------- |:------------------ |:------------- |:-------------- |
| 0.06 s         | 1.2 s              | > 30 s        | 6.4 s          |

See the [full comparison](https://paolosarti.github.io/AStarSearch.jl/dev/comparison/), that includes how it was measured and where the others are faster, and [how to represent the states compactly](https://paolosarti.github.io/AStarSearch.jl/dev/examples/15puzzle/).

## Installation

In the Julia Pkg REPL, type: `add AStarSearch`

It requires at least Julia 1.10.

## Usage

`astar(neighbours, start, goal; heuristic=defaultheuristic, cost=defaultcost, isgoal=defaultisgoal, hashfn=hash, timeout=Inf, maxcost=Inf, enable_closedset=true, reopen_closedset=false, weight=1)`

Execute the A* algorithm to get the best path from the start state to reach a goal condition.
Only the first 3 arguments are mandatory, all the others are optional.

It returns a structure in which the `status` field is a Symbol that can be either:

  - `:success`: the algorithm found a path from start to goal
  - `:timeout`: the algorithm timed out, a partial path to the best state is returned in the `path` field
  - `:nopath`: the algorithm didn't find any path to a goal, the path to the best state is still returned

The other fields are:

  - `path`: an array of states from the start state to the goal or the best found state
  - `cost`: the cost of the returned path
  - `closedsetsize`: how many states the algorithm tested if they were a goal (size of the closed set)
  - `opensetsize`: how many states were still in the open set when the algorithm ended

## Arguments

  - `neighbours`: a function that takes a state and returns the neighbour states as an array (or iterable)
  - `start`: the starting state, the type of the state is completely unrestricted
  - `goal`: the goal state, the type is unrestricted, usually it's the same as the start
  - `heuristic`: a function that given a state and the goal returns an estimate of the cost to reach goal. This estimate should be optimistic (never more than the real cost) and consistent (it never decreases by more than the cost of a transition) if you want to be sure to get the best path. If it's optimistic but not consistent, see `reopen_closedset`. Notice that the best path could be very expensive to find: if a good but not guaranteed optimal path is enough, see `weight`
  - `cost`: a function that takes the current state and a neighbour and returns the cost to do that state transition. By default all transitions cost 1. Costs can't be negative
  - `isgoal`: a function that takes a state and the goal and evaluates if the goal is reached (by default ==)
  - `hashfn`: a function that takes a state and returns a compact representation to use as dictionary key (usually one of UInt, Int, String), by default it is the base hash function. This is a very important field for composite states in order to avoid duplications. *WARNING* states with arrays as fields might return a different hash every time! If this is the case, please pass an hashfn that always returns the same value for the same state!
  - `timeout`: timeout in number of seconds after which the algorithm stops returning the best partial path to the state with the lowest heuristic, by default it is unrestricted. Please notice that the algorithm wil run _AT LEAST_ the specified time.
  - `maxcost`: a maximum bound of the accumulated cost of the path, this can result in a :nopath result even if a path to the goal (with a greater cost) exists. By default it is Inf
  - `enable_closedset`: keep track of already visited nodes to avoid visiting them again, you might want to disable this if you know there isn't any loop in the state space graph (by default true)
  - `reopen_closedset`: visit again an already visited node when a cheaper path to it is found (by default false). Enable it to be sure to get the best path when the heuristic is optimistic but not consistent. Avoid it with heuristics that overestimate or a `weight` greater than 1: the search could become much slower
  - `weight`: multiply the heuristic by this number (by default 1). With a weight greater than 1 the algorithm will usually be much faster, and the cost of the path is at most `weight` times the best one, if the heuristic is optimistic and consistent. If the weight isn't an integer the cost is a floating point number

### IDA\*

`idastar(neighbours, start, goal; heuristic=defaultheuristic, cost=defaultcost, isgoal=defaultisgoal, hashfn=hash, timeout=Inf, maxcost=Inf, enable_closedset=true, reopen_closedset=false, weight=1, tablesize=2^16)`

[Iterative deepening A\*](https://en.wikipedia.org/wiki/Iterative_deepening_A*) finds paths with the same cost as `astar`, but it doesn't keep the visited states, so the memory it needs only grows with the length of the path. It is usually slower, because it visits the same states more than once: use it when `astar` runs out of memory. For example, on a hard 15 puzzle that needs 56 moves, with a simple heuristic (a [stronger one](https://paolosarti.github.io/AStarSearch.jl/dev/examples/15puzzle/) makes both much faster):

|           | Time | Peak memory of the process |
|:--------- |:---- |:-------------------------- |
| `astar`   | 20 s | 4 GB                       |
| `idastar` | 81 s | 0.3 GB                     |

The arguments and the result are the same as `astar`, with these differences:

  - `heuristic`: it only has to be optimistic to be sure to get the best path, even if it's not consistent
  - `tablesize`: how many visited states to remember at most, to avoid visiting them again. By default 65536 (2^16), 0 disables it. The cost of the path doesn't depend on it
  - `enable_closedset`: false is the same as `tablesize = 0`
  - `reopen_closedset`: it has no effect, a state is always visited again when a cheaper path to it is found
  - `closedsetsize` in the result counts the same state each time it is expanded

It works well when many states have the same estimated total cost, like in puzzles where every move costs 1. Avoid it on large grids and mazes, where many paths lead to the same states, and when the costs are almost all different: it can be thousands of times slower than `astar`.

### Anytime A\*

`anytime_astar(neighbours, start, goal; heuristic=defaultheuristic, cost=defaultcost, isgoal=defaultisgoal, hashfn=hash, timeout=Inf, maxcost=Inf, enable_closedset=true, reopen_closedset=false, weight=3)`

When its time is over `astar` only returns a partial path. `anytime_astar` starts from a high `weight` to quickly find a path to the goal, then it improves it with lower and lower weights, until it is the best one or the `timeout` is over. For example, on ten 15 puzzles shuffled with 1000 random moves:

| Timeout | Solved by `astar` | Solved by `anytime_astar` | Cost of `anytime_astar`, compared to the best |
|:------- |:----------------- |:------------------------- |:--------------------------------------------- |
| 0.01 s  | 0 of 10           | 10 of 10                  | 1.13                                          |
| 0.1 s   | 1 of 10           | 10 of 10                  | 1.06                                          |
| 1 s     | 7 of 10           | 10 of 10                  | 1.00                                          |

The arguments and the result are the same as `astar`, with these differences:

  - `status` in the result is `:success` every time a path to the goal was found, even if the `timeout` ended the search
  - `bound` in the result: the cost is at most `bound` times the best one. It is 1 if no better path exists, and `Inf` if the goal wasn't reached. It is only right if the heuristic is optimistic
  - `weight`: the one of the first search, at least 1
  - `closedsetsize` in the result counts the same state each time it is expanded

### Bidirectional A\*

`bidirectional_astar(neighbours, start, goal; heuristic=defaultheuristic, cost=defaultcost, isgoal=defaultisgoal, hashfn=hash, timeout=Inf, maxcost=Inf, enable_closedset=true, reopen_closedset=false, weight=1, predecessors=neighbours)`

It searches from the start and from the goal at the same time, until the two searches meet and no better path can exist. The paths have the same cost as the ones of `astar`. It is much faster when the heuristic is weak or missing, while with a strong one `astar` can be better. For example, with a timeout of 3 and 10 seconds for each puzzle:

| 15 puzzles                                       | `astar`                   | `bidirectional_astar` |
|:------------------------------------------------ |:------------------------- |:--------------------- |
| Shuffled with 50 random moves, no heuristic      | 7 of 10 in 12 s           | 10 of 10 in 0.1 s     |
| Shuffled with 1000 random moves, linear conflict | 10 of 10 in 10 s          | 10 of 10 in 33 s      |

The arguments and the result are the same as `astar`, with these differences:

  - `goal`: it has to be a state of the same type as `start`, and `isgoal` can't be changed, because the second search begins from the goal. Use `astar` if the goal is a condition
  - `predecessors`: a function that returns the states that have the given one as a neighbour. It isn't necessary if every move can be undone
  - `heuristic`: the second search calls it as `heuristic(start, state)`, to estimate the cost from the start to a state. A heuristic that ignores its second argument, because it only works for one goal, still finds the best path
  - `status` in the result is `:timeout` also when a path to the goal was found, but there wasn't enough time to be sure that it is the best one
  - `reopen_closedset` and `weight` give the same guarantees as in `astar`, but enabling the first one, or a `weight` greater than 1, makes the search end later

### Uninformed Search Algorithms

This package exports also some uninformed search algorithms to compare the performance of astar, or to use when you don't have an explicit heuristic or cost. The interface of each function is almost identical, you can use any algorithm as a drop-in replacement for `astar`, but the parameters about cost and heuristic wil be ignored (`heuristic`, `cost`, `maxcost`), they have instead a `maxdepth` parameter to limit the depth of the search.

The exported functions are:

  - `depthfirst`
  - `breadthfirst`
  - `iterative_deepening`

#### Depth First

This algorithm expands the neighbours as far as it can until there are no more neighbours for a state or the `maxdepth` limit is reached. The `enable_closedset` is enabled by default to avoid loops, but it might hide some paths to the goal if multiple paths are possible.

#### Breadth First

This algorithm searches first all the states at the same depth, ensuring that the best solution is always found, but it is usually slower.

#### Iterative Deepening

This algorithm iteratively executes depth first search at different levels of `maxdepth` so like breadth first it finds a path with the minimum number of steps, but it visits the states near the start many times. The `enable_closedset` is enabled by default: without it, the search might never end if the goal is unreachable and the state space has loops.

### Examples

It's a very general algorithm so you can solve shortest paths in mazes but also all sorts of puzzles such as the [15 Puzzle](https://en.wikipedia.org/wiki/15_puzzle).
The `examples` folder has a maze, a [torus puzzle](https://paolosarti.github.io/AStarSearch.jl/dev/examples/torus/), [pancake sorting](https://paolosarti.github.io/AStarSearch.jl/dev/examples/pancake/) and the [Tower of Hanoi](https://paolosarti.github.io/AStarSearch.jl/dev/examples/hanoi/) with four pegs, and the 15 Puzzle is explained [in the documentation](https://paolosarti.github.io/AStarSearch.jl/dev/examples/15puzzle/).

For grids, maps, graphs in memory or planning languages, see the [related packages](https://paolosarti.github.io/AStarSearch.jl/dev/related/).

If you want to find the best path in a maze using the manhattan heuristic you can do the following:

```julia
using Test
using AStarSearch

# Directions are seen as cartesian indexes so that they can be added to a position to get the next position
const UP = CartesianIndex(-1, 0)
const DOWN = CartesianIndex(1, 0)
const LEFT = CartesianIndex(0, -1)
const RIGHT = CartesianIndex(0, 1)
const DIRECTIONS = [UP, DOWN, LEFT, RIGHT]

# manhattan distance between positions in the maze matrix
manhattan(a::CartesianIndex, b::CartesianIndex) = sum(abs.((b - a).I))
# check to be in the maze and filter out moves that go into walls
function mazeneighbours(maze, p)
  res = CartesianIndex[]
  for d in DIRECTIONS
    n = p + d
    if 1 ≤ n[1] ≤ size(maze)[1] && 1 ≤ n[2] ≤ size(maze)[2] && !maze[n]
      push!(res, n)
    end
  end
  return res
end

function solvemaze(maze, start, goal)
  currentmazeneighbours(state) = mazeneighbours(maze, state)
  # Here you can use any of the exported search functions, they all share the same interface, but they won't use the heuristic and the cost
  return astar(currentmazeneighbours, start, goal, heuristic = manhattan)
end

# 0 = free cell, 1 = wall
maze = [
  0 0 1 0 0;
  0 1 0 0 0;
  0 1 0 0 1;
  0 0 0 1 1;
  1 0 1 0 0
] .== 1
start = CartesianIndex(1, 1)
goal = CartesianIndex(1, 5)

res = solvemaze(maze, start, goal)
@test res.status == :success
@test res.path == CartesianIndex{2}[
  CartesianIndex(1, 1),
  CartesianIndex(2, 1),
  CartesianIndex(3, 1),
  CartesianIndex(4, 1),
  CartesianIndex(4, 2),
  CartesianIndex(4, 3),
  CartesianIndex(3, 3),
  CartesianIndex(2, 3),
  CartesianIndex(2, 4),
  CartesianIndex(1, 4),
  CartesianIndex(1, 5),
]
@test res.cost == 10
```

### Development

The repository has [pre-commit](https://pre-commit.com) hooks. They need `julia` on your `PATH`, and have to be enabled once per clone:

```
pip install pre-commit
pre-commit install
```

Every commit then:

  - runs the tests, which also format the Julia files, and checks that they cover 100% of `src`
  - rebuilds the documentation in `docs/build`, if the commit touches `src`, `docs` or `Project.toml`. The build fails on broken references, failing doctests and docstrings missing from the manual

If the formatter changes some files the commit stops: `git add` them and commit again. To run every hook by hand use `pre-commit run --all-files`.

### Changelog

See [CHANGELOG.md](CHANGELOG.md) for a list of notable changes across versions.
