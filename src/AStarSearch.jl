"""
    AStarSearch

A collection of state space search algorithms, with A* and its variants at the centre.

# Main Features
- Generic A* implementation that works with any state type
- Memory-efficient implementation with optional closed set
- Parallel A*, that uses more threads
- IDA* for the searches that don't fit in memory
- Parallel IDA*, that uses more threads
- A* on the disk, for searches of hours or days with a limit on the memory
- Memory-bounded A*, that uses a chosen amount of memory to be faster than IDA*
- Weighted and anytime A* for when there isn't enough time to find the best path
- Bidirectional A*, from the start and from the goal at the same time
- Uninformed search algorithms (DFS, BFS, iterative deepening)
- Customizable heuristic, cost, and neighbor functions
- Support for timeout and maximum cost constraints, and for the cost of an already known path

# Exports
- Main function: `astar`
- The same as `astar`, with more threads: `parallel_astar`
- Paths with the same cost using much less memory, but slower: `idastar`
- The same as `idastar`, with more threads: `parallel_idastar`
- Paths with the same cost keeping a limited number of states: `memory_bounded_astar`
- Paths with the same cost keeping the states on the disk: `disk_astar`
- A path as soon as possible, improved until the time is over: `anytime_astar`
- The best path searched from both sides, when the goal is a known state: `bidirectional_astar`
- Strong heuristics from a simplified version of the problem: `PatternDatabase`, with
  `permutationindex` and `permutationcount` to number the patterns
- Helper functions: `defaultheuristic`, `defaultcost`, `defaultisgoal`
- Types: `AStarResult`, `AnytimeAStarResult`
- Uninformed search: `depthfirst`, `breadthfirst`, `iterative_deepening`
"""
module AStarSearch

export astar, parallel_astar, idastar, parallel_idastar, anytime_astar, bidirectional_astar
export memory_bounded_astar, disk_astar
export depthfirst, breadthfirst, iterative_deepening
export PatternDatabase, permutationindex, permutationcount
export defaultheuristic, defaultcost, defaultisgoal
export AStarResult, AnytimeAStarResult

include("common.jl")
include("uninformed_search.jl")
include("heap.jl")
include("state_index.jl")
include("a_star.jl")
include("parallel_a_star.jl")
include("ida_star.jl")
include("parallel_ida_star.jl")
include("memory_bounded_a_star.jl")
include("anytime_a_star.jl")
include("disk_a_star.jl")
include("bidirectional_a_star.jl")
include("pattern_database.jl")
include("show.jl")

# until version 0.10 the uninformed searches had their own type for the result
Base.@deprecate_binding UninformedSearchResult AStarResult
export UninformedSearchResult

end # module
