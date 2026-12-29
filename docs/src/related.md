# Related Packages

AStarSearch.jl searches paths between states of any type, that are generated during the search by a function. If your problem has a more specific shape, one of these packages could be a better choice.

## State Spaces

  - [AnytimeWeightedAStar.jl](https://github.com/bhatiaabhinav/AnytimeWeightedAStar.jl): weighted and anytime A\*, also with random weights. The problem is described by a type with some methods, and the path is a list of actions. See the comparison below
  - [ImplicitGraphs.jl](https://github.com/scheinerman/ImplicitGraphs.jl): graphs defined by a function that returns the neighbours, with the shortest path by number of steps, also with a bidirectional search. There are no costs

## Planning

  - [SymbolicPlanners.jl](https://github.com/JuliaPlanners/SymbolicPlanners.jl): many forward, backward and bidirectional planners, for problems written in the PDDL language
  - [HybridAStar.jl](https://github.com/CU-ADCL/HybridAStar.jl): paths for vehicles, in a continuous space

## Grids and Maps

  - [Agents.jl](https://github.com/JuliaDynamics/Agents.jl): agent based models, with A\* to move the agents
  - [AStarGridSearch.jl](https://github.com/ngharrison/AStarGridSearch.jl): distances from a cell of a 2D grid to many others
  - [LightOSM.jl](https://github.com/JuliaDynamics/LightOSM.jl): shortest paths on the roads of OpenStreetMap
  - [MultiAgentPathFinding.jl](https://github.com/gdalle/MultiAgentPathFinding.jl): paths for many agents that must not collide

## Graphs

  - [Graphs.jl](https://github.com/JuliaGraphs/Graphs.jl): the standard package for graphs, with A\*, Dijkstra and many other algorithms. It is the best choice when the whole graph is known and fits in memory

## Comparison with AnytimeWeightedAStar.jl

[`anytime_astar`](@ref) and AnytimeWeightedAStar.jl 2.4.0 solve the same kind of problem. Both found the best cost on 10,000 random graphs, with heuristics that were optimistic but usually not consistent.

These are ten 15 puzzles shuffled with 1000 random moves, with the heuristic and the integer boards of the [15-puzzle example](examples/15puzzle.md). The cost is the average of the solved ones, compared to the best:

| Timeout | `anytime_astar` | AnytimeWeightedAStar.jl |
|:------- |:--------------- |:----------------------- |
| 0.01 s  | 10 solved, 1.09 | 9 solved, 1.35          |
| 0.1 s   | 10 solved, 1.07 | 10 solved, 1.10         |
| 1 s     | 10 solved, 1.00 | 10 solved, 1.07         |

And this is the time to be sure that the path is the best one, on four of the same boards:

| Moves | `anytime_astar` | AnytimeWeightedAStar.jl |
|:----- |:--------------- |:----------------------- |
| 52    | 0.03 s          | 0.6 s                   |
| 54    | 0.3 s           | 2.1 s                   |
| 56    | 0.7 s           | 5.0 s                   |
| 64    | 0.6 s           | 10.5 s                  |

How to read them:

  - AnytimeWeightedAStar.jl was used with the weights 3, 2, 1.5 and 1, changing to the next one each time a better path is found. With other weights the results change: they are a choice of the user, while [`anytime_astar`](@ref) lowers its weight by itself
  - It compares the states directly, while AStarSearch.jl compares the values of `hashfn`. Use `hashfn = identity` to do the same here, see [Hash Function and State Management](@ref)
  - It can also stop after a number of expanded states, and it returns all the paths found and when, that AStarSearch.jl doesn't
  - In the version 2.4.0, if the start is already the goal it looks for a path that leaves it and comes back

The comparison can be repeated with `julia benchmark/compare_anytime.jl`.
