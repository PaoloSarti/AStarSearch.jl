# States expanded in a second on each puzzle of AStarSearchPuzzles, for the table in docs/src/speed.md:
#
#   julia --project=examples --threads=4 benchmark/speed.jl
#   julia --project=examples --threads=4 benchmark/speed.jl Hanoi Sokoban # only some of them
#
# The tables of the heuristics are made before, and the compilation is not included

using AStarSearch
using AStarSearchPuzzles
using AStarSearchPuzzles: AlignmentPuzzle, ParkingPuzzle, PlanningPuzzle, SokobanPuzzle
using Random

const PUZZLES = [
  "Knight" => Knight((0, 0), (1000, 650)),
  "Maze" => Maze(1000, 1000; rng = Xoshiro(1)),
  "15 puzzle" => Puzzle15([6 12 5 9; 1 0 15 10; 3 4 8 14; 11 13 7 2]),
  "24 puzzle" =>
    Puzzle24([1 3 9 10 5; 6 18 8 4 15; 7 11 21 13 20; 17 2 22 14 19; 16 12 23 24 0]),
  "Rubik's Cube" => RubiksCube("L2 U L F' L2 U B' F D' B F' U'"),
  "Torus puzzle" => Torus(100; rng = Xoshiro(3)),
  "Pancakes" => Pancakes(12; effort = true, rng = Xoshiro(1)),
  "Hanoi" => Hanoi(12),
  "Sokoban" => Sokoban(SokobanPuzzle.LEVELS[3]),
  "Sequence alignment" => Alignment(last.(AlignmentPuzzle.GLOBINS); gap = 5),
  "Rover" => Rover(; step = 0.02),
  "Parking" => ParkingPuzzle.street(; bin = 0.125),
  "Planning" =>
    PlanningPuzzle.logistics(3, PlanningPuzzle.random_packages(3, 6; rng = Xoshiro(13))),
]

# The median of more runs, or only one if it's stopped by the timeout: it has expanded states anyway
function measure(puzzle, search, heuristic; runs = 3, timeout = 5)
  function run()
    GC.gc()
    time = @elapsed result = solve(puzzle, search; heuristic, timeout)
    return (; time, expanded = result.closedsetsize, result.status)
  end
  first = run()
  first.status == :timeout && return first
  results = [first; [run() for _ = 2:runs]]
  return sort(results; by = result -> result.expanded / result.time)[cld(runs, 2)]
end

function main(searches, names)
  for (name, puzzle) in PUZZLES
    isempty(names) || name in names || continue
    # with its heuristic the knight goes straight to the goal, and there is nothing to measure
    heuristic = puzzle isa Knight ? defaultheuristic : AStarSearchPuzzles.heuristic(puzzle)
    for search in searches
      solve(puzzle, search; heuristic, timeout = 0.5) # to compile it
      (; time, expanded, status) = measure(puzzle, search, heuristic)
      speed = round(Int, expanded / time)
      println(
        join((name, search, status, expanded, round(time; sigdigits = 3), speed), '\t'),
      )
    end
  end
end

main((astar, idastar, parallel_astar, parallel_idastar), ARGS)
