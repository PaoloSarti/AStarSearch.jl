# AStarSearch.jl

[![Build Status](https://github.com/PaoloSarti/AStarSearch.jl/workflows/CI/badge.svg)](https://github.com/PaoloSarti/AStarSearch.jl/actions?query=workflow%3ACI+branch%3Amain)
[![codecov](https://codecov.io/gh/PaoloSarti/AStarSearch.jl/branch/main/graph/badge.svg?token=So4UrAd64G)](https://codecov.io/gh/PaoloSarti/AStarSearch.jl)
[![Aqua QA](https://raw.githubusercontent.com/JuliaTesting/Aqua.jl/master/badge.svg)](https://github.com/JuliaTesting/Aqua.jl)
[![Documentation](https://img.shields.io/badge/docs-stable-blue.svg)](https://paolosarti.github.io/AStarSearch.jl)

A collection of [state space search](https://en.wikipedia.org/wiki/State_space_search) algorithms in Julia, with [A\*](https://en.wikipedia.org/wiki/A*_search_algorithm) and its variants at the centre: weighted, anytime, iterative deepening, parallel, memory-bounded and bidirectional. The goal of the project is to bring state-of-the-art search research to Julia, behind one simple interface.

You describe the problem with a function that returns the neighbours of a state, and optionally a heuristic and a cost. The states can be of any type and are generated during the search, so the state space can be far too large to fit in memory.

### Which Algorithm to Use

| Your problem                                                             | Algorithm                                             | Path found                                                           |
|:-------------------------------------------------------------------------|:------------------------------------------------------|:---------------------------------------------------------------------|
| You have a heuristic, or costs that aren't all the same: start from here | `astar`                                               | The best one                                                         |
| A good path is enough                                                    | `astar` with a `weight` greater than 1                | At most `weight` times the best cost                                 |
| The time is limited, and any path is better than none                    | `anytime_astar`                                       | The best one found in time, and how far from the best cost it can be |
| `astar` is too slow, and there are more threads                          | `parallel_astar`                                      | The best one                                                         |
| `astar` runs out of memory                                               | `memory_bounded_astar`                                | The best one, storing at most `maxstates` states                     |
| The same, but there is memory only for the current path                  | `idastar`                                             | The best one, but it's usually slower                                |
| The same, with more threads                                              | `parallel_idastar`                                    | The best one                                                         |
| The goal is a known state, and the heuristic is weak or missing          | `bidirectional_astar`                                 | The best one                                                         |
| All the moves cost the same, and there is no heuristic                   | `breadthfirst`                                        | One with the fewest steps                                            |
| The same, but `breadthfirst` runs out of memory                          | `iterative_deepening` with `enable_closedset = false` | One with the fewest steps, but it's slower                           |
| Any path is fine, no matter how long                                     | `depthfirst`                                          | The first one found                                                  |

All of them take the same arguments, so you can start with `astar` and swap it for another one without rewriting the problem. There are only a few differences, explained in [Usage](#usage). The documentation has [more advice on when each variant is a good fit](https://paolosarti.github.io/AStarSearch.jl/dev/#Implementation-Details), and the [to-do list](TODO.md) has the algorithms that could come next.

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

`astar(neighbours, start, goal; heuristic=defaultheuristic, cost=defaultcost, isgoal=defaultisgoal, hashfn=identity, timeout=Inf, maxcost=Inf, enable_closedset=true, reopen_closedset=false, weight=1)`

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
  - `hashfn`: a function that takes a state and returns the key that identifies it: states with equal keys count as the same one. By default it is `identity`, so the keys are the states themselves, like in a `Dict`. *WARNING* if your states are structs with arrays or other mutable fields, define both `==` and `hash(state, h::UInt)` for them, otherwise equal states are never recognized and the search might not end! With `hashfn=hash` only a number is kept for each state: it can be faster with big states, but different states with the same hash are confused, so the result could be wrong
  - `timeout`: timeout in number of seconds after which the algorithm stops returning the best partial path to the state with the lowest heuristic, by default it is unrestricted. Please notice that the algorithm wil run _AT LEAST_ the specified time.
  - `maxcost`: a maximum bound of the accumulated cost of the path, this can result in a :nopath result even if a path to the goal (with a greater cost) exists. By default it is Inf
  - `enable_closedset`: keep track of already visited nodes to avoid visiting them again, you might want to disable this if you know there isn't any loop in the state space graph (by default true)
  - `reopen_closedset`: visit again an already visited node when a cheaper path to it is found (by default false). Enable it to be sure to get the best path when the heuristic is optimistic but not consistent. Avoid it with heuristics that overestimate or a `weight` greater than 1: the search could become much slower
  - `weight`: multiply the heuristic by this number (by default 1). With a weight greater than 1 the algorithm will usually be much faster, and the cost of the path is at most `weight` times the best one, if the heuristic is optimistic and consistent. If the weight isn't an integer the cost is a floating point number

### Parallel A\*

`parallel_astar(neighbours, start, goal; heuristic=defaultheuristic, cost=defaultcost, isgoal=defaultisgoal, hashfn=identity, timeout=Inf, maxcost=Inf, enable_closedset=true, reopen_closedset=false, weight=1, ntasks=Threads.nthreads())`

It finds paths with the same cost as `astar` with more threads: start Julia with `julia --threads=auto`. Each thread stores and expands a part of the states, chosen from their hash. On ten hard 15 puzzles it takes 5 s with 4 threads on 4 cores, while `astar` takes 9.5 s. The gain is higher when `neighbours`, `heuristic` or `cost` are slow.

The arguments and the result are the same as `astar`, with these differences:

  - `neighbours`, `heuristic`, `cost`, `isgoal` and `hashfn` are called by more threads at the same time, so they can't change anything that they share, for example a dictionary with their previous results or an array that they return each time with a different content
  - `heuristic`: it only has to be optimistic to be sure to get the best path, or one that costs at most `weight` times the best, even if it's not consistent. If it can overestimate the search could be much slower than `astar`: use `weight` instead of multiplying it
  - `reopen_closedset`: by default a visited state is visited again only when it's needed for the cost of the path to be right. If it's true, each time a cheaper path to it is found
  - `ntasks`: in how many tasks to split the search, by default one for each thread
  - `path` in the result can change each time, if more than one has the best cost
  - `status` is `:timeout` also when the goal was reached, but there was no time to be sure that the path is the best one. In that case `path` reaches the goal

Avoid it on searches that take less than a few tens of milliseconds, and with only one thread.

### IDA\*

`idastar(neighbours, start, goal; heuristic=defaultheuristic, cost=defaultcost, isgoal=defaultisgoal, hashfn=identity, timeout=Inf, maxcost=Inf, enable_closedset=true, reopen_closedset=false, weight=1, tablesize=2^16)`

[Iterative deepening A\*](https://en.wikipedia.org/wiki/Iterative_deepening_A*) finds paths with the same cost as `astar`, but it doesn't keep the visited states, so the memory it needs only grows with the length of the path. It is usually slower, because it visits the same states more than once: use it when `astar` runs out of memory. For example, on a hard 15 puzzle that needs 56 moves, with a simple heuristic (a [stronger one](https://paolosarti.github.io/AStarSearch.jl/dev/examples/15puzzle/) makes all of them much faster):

|                        | Time | Peak memory of the process |
|:---------------------- |:---- |:-------------------------- |
| `astar`                | 23 s | 3.5 GB                     |
| `memory_bounded_astar` | 17 s | 0.5 GB                     |
| `idastar`              | 71 s | 0.3 GB                     |

The arguments and the result are the same as `astar`, with these differences:

  - `heuristic`: it only has to be optimistic to be sure to get the best path, even if it's not consistent
  - `tablesize`: how many visited states to remember at most, to avoid visiting them again. By default 65536 (2^16), 0 disables it. The cost of the path doesn't depend on it
  - `enable_closedset`: false is the same as `tablesize = 0`
  - `reopen_closedset`: it has no effect, a state is always visited again when a cheaper path to it is found
  - `closedsetsize` in the result counts the same state each time it is expanded

It works well when many states have the same estimated total cost, like in puzzles where every move costs 1. Avoid it on large grids and mazes, where many paths lead to the same states, and when the costs are almost all different: it can be thousands of times slower than `astar`.

### Parallel IDA\*

`parallel_idastar(neighbours, start, goal; heuristic=defaultheuristic, cost=defaultcost, isgoal=defaultisgoal, hashfn=identity, timeout=Inf, maxcost=Inf, enable_closedset=true, reopen_closedset=false, weight=1, tablesize=2^16, ntasks=Threads.nthreads())`

It is `idastar` with more threads: start Julia with `julia --threads=auto`. On ten hard 15 puzzles it takes 4.3 s with 4 threads on 4 cores, while `idastar` takes 14.5 s.

The arguments and the result are the same as `idastar`, with these differences:

  - `neighbours`, `heuristic`, `cost`, `isgoal` and `hashfn` are called by more threads at the same time, so they can't change anything that they share, for example a dictionary with their previous results or an array that they return each time with a different content
  - `ntasks`: in how many tasks to split the search, by default one for each thread
  - `tablesize`: each task has its own table of this size
  - `path` in the result can change each time, if more than one has the best cost

Avoid it when many paths lead to the same states, because each thread only remembers the ones that it visited itself, and on searches that take less than a few milliseconds.

### Memory-bounded A\*

`memory_bounded_astar(neighbours, start, goal; heuristic=defaultheuristic, cost=defaultcost, isgoal=defaultisgoal, hashfn=identity, timeout=Inf, maxcost=Inf, enable_closedset=true, reopen_closedset=false, weight=1, maxstates=10^6, tablesize=maxstates)`

It is a hybrid of the two: it runs `astar` until it has stored `maxstates` states, then it continues from the open ones with a depth first search like the one of `idastar`, that doesn't store any more. The paths have the same cost as the ones of `astar`. Its time and memory on a hard 15 puzzle are in the table above.

The arguments and the result are the same as `astar`, with these differences:

  - `maxstates`: how many states to store at most. A million needs 100 to 200 MB if a state is a single number, and more if it's bigger
  - `tablesize`: how many of the states visited after the limit to remember at most, to avoid visiting them again. 0 disables it
  - `enable_closedset`: false also disables that table
  - `status` in the result is `:timeout` also when a path to the goal was found, but there wasn't enough time to be sure that it is the best one
  - `closedsetsize` in the result counts the same state each time it is expanded, after reaching the limit

Avoid it on grids, mazes and other problems where many paths lead to the same states, unless `maxstates` is close to the number of states that `astar` needs.

### Anytime A\*

`anytime_astar(neighbours, start, goal; heuristic=defaultheuristic, cost=defaultcost, isgoal=defaultisgoal, hashfn=identity, timeout=Inf, maxcost=Inf, enable_closedset=true, reopen_closedset=false, weight=3)`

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

`bidirectional_astar(neighbours, start, goal; heuristic=defaultheuristic, cost=defaultcost, isgoal=defaultisgoal, hashfn=identity, timeout=Inf, maxcost=Inf, enable_closedset=true, reopen_closedset=false, weight=1, predecessors=neighbours)`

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

### Pattern Databases

`PatternDatabase(neighbours, goal; index, size, predecessors=neighbours, cost=defaultcost, type=UInt8)`

A strong heuristic often makes more difference than the algorithm. A pattern database is a table with the exact costs of a simplified problem, for example a puzzle where only some of the pieces matter, that is computed once and then used as a heuristic for the complete one. The [documentation](https://paolosarti.github.io/AStarSearch.jl/dev/#Heuristics-from-Pattern-Databases) explains how to make one, and the 24 puzzle and the Rubik's Cube are complete examples.

### Uninformed Search Algorithms

Use these algorithms when you don't have a heuristic or a cost. They accept the same arguments as `astar`, but they ignore the ones about cost and heuristic (`heuristic`, `cost`, `maxcost`, `reopen_closedset`, `weight`). They have instead a `maxdepth` parameter to limit the depth of the search.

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

The interface is very general, so you can find shortest paths in mazes but also solve all sorts of puzzles such as the [15 Puzzle](https://en.wikipedia.org/wiki/15_puzzle).
The `examples` folder has a maze, the [24 puzzle](https://paolosarti.github.io/AStarSearch.jl/dev/examples/24puzzle/), the [Rubik's Cube](https://paolosarti.github.io/AStarSearch.jl/dev/examples/rubik/), a [torus puzzle](https://paolosarti.github.io/AStarSearch.jl/dev/examples/torus/), [pancake sorting](https://paolosarti.github.io/AStarSearch.jl/dev/examples/pancake/) and the [Tower of Hanoi](https://paolosarti.github.io/AStarSearch.jl/dev/examples/hanoi/) with four pegs, and the 15 Puzzle is explained [in the documentation](https://paolosarti.github.io/AStarSearch.jl/dev/examples/15puzzle/).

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
  # Here you can use any of the exported search functions, they all share the same interface. The uninformed ones ignore the heuristic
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

### References

These are the papers behind each algorithm. The [documentation](https://paolosarti.github.io/AStarSearch.jl/dev/references/) has the full citations, and explains where the implementation is different from them.

| Algorithm            | Papers                                                                                                                                                                                                                        |
|:---------------------|:------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------|
| A\*                  | [Hart et al. (1968)](https://doi.org/10.1109/TSSC.1968.300136)                                                                                                                                                                |
| Weighted A\*         | [Pohl (1970)](https://doi.org/10.1016/0004-3702%2870%2990007-X), [Likhachev et al. (2003)](https://proceedings.neurips.cc/paper/2003/hash/ee8fe9093fbbb687bef15a38facc44d2-Abstract.html)                                     |
| Parallel A\*         | [Kishimoto et al. (2013)](https://doi.org/10.1016/j.artint.2012.10.007), [Burns et al. (2010)](https://doi.org/10.1613/jair.3094)                                                                                             |
| IDA\*                | [Korf (1985)](https://doi.org/10.1016/0004-3702%2885%2990084-0), [Reinefeld and Marsland (1994)](https://doi.org/10.1109/34.297950)                                                                                           |
| Parallel IDA\*       | [Rao et al. (1987)](https://cdn.aaai.org/AAAI/1987/AAAI87-032.pdf)                                                                                                                                                            |
| Memory-bounded A\*   | [Bu and Korf (2019)](https://doi.org/10.24963/ijcai.2019/168)                                                                                                                                                                 |
| Anytime A\*          | [Likhachev et al. (2003)](https://proceedings.neurips.cc/paper/2003/hash/ee8fe9093fbbb687bef15a38facc44d2-Abstract.html), [Hansen and Zhou (2007)](https://doi.org/10.1613/jair.2096)                                         |
| Bidirectional A\*    | Sadhukhan (2013), [Sewell and Jacobson (2021)](https://doi.org/10.1016/j.artint.2020.103405), [Ikeda et al. (1994)](https://doi.org/10.1109/VNIS.1994.396824), [Kwa (1989)](https://doi.org/10.1016/0004-3702%2889%2990069-6) |
| Pattern databases    | [Culberson and Schaeffer (1998)](https://doi.org/10.1111/0824-7935.00065), [Korf (1997)](https://cdn.aaai.org/AAAI/1997/AAAI97-109.pdf), [Korf and Felner (2002)](https://doi.org/10.1016/S0004-3702%2801%2900092-3), [Felner et al. (2004)](https://doi.org/10.1613/jair.1480) |
| Breadth first search | Moore (1959)                                                                                                                                                                                                                  |
| Depth first search   | [Tarjan (1972)](https://doi.org/10.1137/0201010)                                                                                                                                                                              |
| Iterative deepening  | [Korf (1985)](https://doi.org/10.1016/0004-3702%2885%2990084-0)                                                                                                                                                               |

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
