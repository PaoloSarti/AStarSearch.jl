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

export Puzzle, solve, moves, showstate
export Alignment, Hanoi, Knight, Maze, Pancakes, Parking, Planning, Puzzle15, Puzzle24
export Rover, RubiksCube, Sokoban, Torus

include("puzzle.jl")

# Each puzzle has its own module, so that they can use the same names for different things
include("alignment.jl")
include("hanoi.jl")
include("knight.jl")
include("maze.jl")
include("packedboard.jl")
include("pancake.jl")
include("parking.jl")
include("planning.jl")
include("puzzle15.jl")
include("puzzle24.jl")
include("rover.jl")
include("rubik.jl")
include("sokoban.jl")
include("torus.jl")

using .AlignmentPuzzle: Alignment
using .HanoiPuzzle: Hanoi
using .KnightPuzzle: Knight
using .MazePuzzle: Maze
using .PancakePuzzle: Pancakes
using .ParkingPuzzle: Parking
using .PlanningPuzzle: Planning
using .FifteenPuzzle: Puzzle15
using .TwentyFourPuzzle: Puzzle24
using .RoverPuzzle: Rover
using .RubikPuzzle: RubiksCube
using .SokobanPuzzle: Sokoban
using .TorusPuzzle: Torus

# The types of the states and of the functions are known here, unlike in AStarSearch.jl, so the
# search can already be compiled for each puzzle. The size of the puzzle doesn't matter. The 24 puzzle
# and the Rubik's Cube are left out, because their databases take too long to be made
function solvesmall()
  puzzles = (
    Alignment(["AR", "A", "R"]),
    Hanoi(2),
    Knight((0, 0), (1, 2)),
    Maze(2, 2),
    Pancakes([2, 1, 3]),
    Pancakes([2, 1, 3]; effort = true),
    Parking(
      ParkingPuzzle.Lot(8, 4, [ParkingPuzzle.Box(7, 3, 1, 1)]),
      ParkingPuzzle.Pose(1.2, 1.5, 0),
      ParkingPuzzle.Pose(1.8, 1.5, 0),
    ),
    PlanningPuzzle.gripper(1),
    Puzzle15(2),
    Rover(RoverPuzzle.Field(1, 1, [], []), (0, 0), (1, 1)),
    Sokoban("#####\n#@\$.#\n#####"),
    Torus(1),
  )
  return map(puzzles) do puzzle
    result = solve(puzzle)
    foreach(state -> showstate(devnull, puzzle, state), result.path)
    return moves(puzzle, result.path)
  end
end

@compile_workload solvesmall()

end # module
