# Related Packages

AStarSearch.jl searches paths between states of any type, that are generated during the search by a function. If your problem has a more specific shape, one of these packages could be a better choice.

## State Spaces

  - [ImplicitGraphs.jl](https://github.com/scheinerman/ImplicitGraphs.jl): graphs defined by a function that returns the neighbours, with the shortest path by number of steps, also with a bidirectional search. There are no costs

## Planning

  - [SymbolicPlanners.jl](https://github.com/JuliaPlanners/SymbolicPlanners.jl): many forward, backward and bidirectional planners, for problems written in the PDDL language
  - [HybridAStar.jl](https://github.com/CU-ADCL/HybridAStar.jl): paths for vehicles, in a continuous space. The [parking example](examples/parking.md) does it with this package

## Grids and Maps

  - [Agents.jl](https://github.com/JuliaDynamics/Agents.jl): agent based models, with A\* to move the agents
  - [AStarGridSearch.jl](https://github.com/ngharrison/AStarGridSearch.jl): distances from a cell of a 2D grid to many others
  - [LightOSM.jl](https://github.com/JuliaDynamics/LightOSM.jl): shortest paths on the roads of OpenStreetMap
  - [MultiAgentPathFinding.jl](https://github.com/gdalle/MultiAgentPathFinding.jl): paths for many agents that must not collide

## Optimization

  - [Metaheuristics.jl](https://github.com/jmejia8/Metaheuristics.jl): evolutionary algorithms and others, to find good values of numbers, permutations or bits when there isn't a path to search. They can also [improve a path](examples/smoothing.md) found by A\*

## Graphs

  - [Graphs.jl](https://github.com/JuliaGraphs/Graphs.jl): the standard package for graphs, with A\*, Dijkstra and many other algorithms. It is the best choice when the whole graph is known and fits in memory
