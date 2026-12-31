"""
Puzzles ready to be solved with the search functions of AStarSearch.jl. Each one has its own type,
and [`solve`](@ref) finds the solution:

```julia
using AStarSearch, AStarSearchPuzzles

solve(Hanoi(8))          # with `astar`
solve(Hanoi(8), idastar) # with another algorithm
```
"""
module AStarSearchPuzzles

using AStarSearch
using CommonSolve: CommonSolve, solve
using PrecompileTools: @compile_workload

export Puzzle, solve, moves
export Hanoi, Sokoban, Puzzle15

include("puzzle.jl")

# Each puzzle has its own module, so that they can use the same names for different things
include("hanoi.jl")
include("sokoban.jl")
include("packedboard.jl")
include("puzzle15.jl")

using .HanoiPuzzle: Hanoi
using .SokobanPuzzle: Sokoban
using .FifteenPuzzle: Puzzle15

# The types of the states and of the functions are known here, unlike in AStarSearch.jl, so the
# search can already be compiled for each puzzle. The size of the puzzle doesn't matter
function solvesmall()
  puzzles = (Hanoi(2), Sokoban("#####\n#@\$.#\n#####"), Puzzle15(2))
  return map(puzzle -> moves(puzzle, solve(puzzle).path), puzzles)
end

@compile_workload solvesmall()

end # module
