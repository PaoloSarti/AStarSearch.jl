# AStarSearch.jl

A collection of [state space search](https://en.wikipedia.org/wiki/State_space_search) algorithms in Julia, with [A\*](https://en.wikipedia.org/wiki/A*_search_algorithm) and its variants at the centre: weighted, anytime, parallel, memory-bounded, iterative deepening and bidirectional. The goal of the project is to bring state-of-the-art search research to Julia, behind one simple interface.

You describe the problem with a function that returns the neighbours of a state, and optionally a heuristic and a cost. The states can be of any type and are generated during the search, so the state space can be far too large to fit in memory, or even infinite.

  - **One interface**: all the algorithms take the same arguments, so you can change algorithm without rewriting the problem
  - **Fast**: your functions are compiled together with the search, that can [expand more than a million states per second](speed.md)
  - **More than one core**: `parallel_astar`, `parallel_idastar` and `disk_astar` use all the threads of Julia
  - **Limits** on the time, the cost and the memory of the search
  - **Tools for strong heuristics**: [`PatternDatabase`](@ref) computes one from a simplified version of the problem
  - **No dependencies**

## Installation

```julia
using Pkg
Pkg.add("AStarSearch")
```

It requires at least Julia 1.10.

## Quick Start

How many moves does a knight need to go from a square to another one, on an infinite chessboard? The state is the position of the knight, and `neighbours` returns the squares that it can reach with a move. The heuristic is an estimate of the remaining moves, that makes the search much shorter:

```jldoctest quickstart
julia> using AStarSearch

julia> const MOVES = [(1, 2), (2, 1), (2, -1), (1, -2), (-1, -2), (-2, -1), (-2, 1), (-1, 2)];

julia> neighbours((x, y)) = [(x + dx, y + dy) for (dx, dy) in MOVES];

julia> function heuristic((x, y), (goalx, goaly))
         dx, dy = abs(goalx - x), abs(goaly - y)
         # a move covers at most 2 squares in a direction, and 3 in total
         return max(cld(dx, 2), cld(dy, 2), cld(dx + dy, 3))
       end;

julia> result = astar(neighbours, (0, 0), (20, 13); heuristic)
AStarResult: success
  path: 12 states, from (0, 0) to (20, 13)
  cost: 11
  closedsetsize: 11
  opensetsize: 66

julia> result.status
:success

julia> result.cost
11

julia> result.path[1:3] # the first squares of the path
3-element Vector{Tuple{Int64, Int64}}:
 (0, 0)
 (1, 2)
 (2, 4)
```

To use another algorithm, change the name of the function:

```jldoctest quickstart
julia> bidirectional_astar(neighbours, (0, 0), (20, 13); heuristic).cost
11
```

[Defining a Problem](problem.md) explains each part, and the examples go from the same [knight](examples/knight.md) to the [Rubik's Cube](examples/rubik.md).

## Performance

`astar` expands from 130,000 to 2.8 million states per second in most of the [examples](puzzles.md), on a virtual machine with a 2.3 GHz Intel Xeon, and `parallel_idastar` up to 18 million with 4 threads:

![States expanded in a second in each puzzle, by astar and by parallel_idastar with 4 threads](assets/speed.png)

[Speed](speed.md) has the numbers, with how many states each puzzle needs. A 15 puzzle that needs 46 moves takes 0.06 s, against 1.2 s for the fastest of the Node and Python libraries we tried: see the [comparison](comparison.md) for all the results and their limits.

What makes the biggest difference, usually in this order, is:

 1. A stronger [heuristic](heuristics.md)
 2. A [compact state](@ref "Choosing the State"), such as a single integer
 3. The [algorithm](algorithms.md)

## Which Algorithm to Use

Start with [`astar`](@ref). It finds the best path, with or without a heuristic, and with any cost. Try another algorithm if it isn't enough:

| If...                                                           | Try                                                                | Path found                                                           |
|:----------------------------------------------------------------|:-------------------------------------------------------------------|:---------------------------------------------------------------------|
| `astar` is too slow, and a good path is enough                  | [`astar`](@ref) with a `weight` greater than 1                     | At most `weight` times the best cost                                 |
| The time is limited, and any path is better than none           | [`anytime_astar`](@ref)                                            | The best one found in time, and how far from the best cost it can be |
| `astar` is too slow, and you need the best path                 | A stronger heuristic, for example with a [`PatternDatabase`](@ref) | The best one                                                         |
| The heuristic is weak or missing, and the goal is a known state | [`bidirectional_astar`](@ref)                                      | The best one                                                         |
| There are more cores to use                                     | [`parallel_astar`](@ref)                                           | The best one                                                         |
| `astar` runs out of memory                                      | [`memory_bounded_astar`](@ref)                                     | The best one, storing at most `maxstates` states                     |
| The same, and there is time and space on the disk               | [`disk_astar`](@ref)                                               | The best one, with a limit on the memory                             |
| There is memory only for the current path                       | [`idastar`](@ref), or [`parallel_idastar`](@ref) with more cores   | The best one, but it's usually slower                                |
| All the moves cost the same, and there is no heuristic          | [`breadthfirst`](@ref)                                             | One with the fewest steps                                            |
| The same, but `breadthfirst` runs out of memory                 | [`iterative_deepening`](@ref) with `enable_closedset = false`      | One with the fewest steps, but it's slower                           |
| Any path is fine, no matter how long                            | [`depthfirst`](@ref)                                               | The first one found                                                  |

"The best one" needs an optimistic heuristic, that is never more than the real cost, and for some algorithms also a consistent one: see [Heuristics](heuristics.md).

These are four of them, looking for the same path around some walls:

![Four searches from a place to another: breadthfirst explores nearly everything, astar much less](assets/searches.gif)

[Choosing an Algorithm](algorithms.md) has more details on each one: how it works, when it is a good or a bad fit, how fast it is and how its arguments are different. The papers behind them are in the [References](references.md).

## Other Packages

For grids, maps, graphs in memory or planning languages, one of the [related packages](related.md) could be a better choice.
