"""
    AStarSearch

A Julia package for efficient pathfinding and state-space search using the A* algorithm
and uninformed search algorithms.

# Main Features
- Generic A* implementation that works with any state type
- Memory-efficient implementation with optional closed set
- IDA* for the searches that don't fit in memory
- Weighted and anytime A* for when there isn't enough time to find the best path
- Bidirectional A*, from the start and from the goal at the same time
- Uninformed search algorithms (DFS, BFS, iterative deepening)
- Customizable heuristic, cost, and neighbor functions
- Support for timeout and maximum cost constraints

# Exports
- Main function: `astar`
- Paths with the same cost using much less memory, but slower: `idastar`
- A path as soon as possible, improved until the time is over: `anytime_astar`
- The best path searched from both sides, when the goal is a known state: `bidirectional_astar`
- Helper functions: `defaultheuristic`, `defaultcost`, `defaultisgoal`, `reconstructpath`
- Types: `AStarNode`, `AStarResult`, `AnytimeAStarResult`, `UninformedSearchResult`
- Uninformed search: `depthfirst`, `breadthfirst`, `iterative_deepening`
"""
module AStarSearch

export astar, idastar, anytime_astar, bidirectional_astar
export depthfirst, breadthfirst, iterative_deepening
export defaultheuristic, defaultcost, defaultisgoal, reconstructpath
export AStarNode, AStarResult, AnytimeAStarResult, UninformedSearchResult

include("common.jl")
include("uninformed_search.jl")
include("heap.jl")
include("a_star.jl")
include("ida_star.jl")
include("anytime_a_star.jl")
include("bidirectional_a_star.jl")

end # module
