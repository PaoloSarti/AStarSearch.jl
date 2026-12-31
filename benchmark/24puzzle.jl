module BenchmarkAStarSearch24Puzzle

using BenchmarkTools
using AStarSearch

push!(LOAD_PATH, joinpath(dirname(@__DIR__), "lib"))
using AStarSearchPuzzles
using AStarSearchPuzzles.TwentyFourPuzzle: TileHeuristic, groupdatabase

const HEURISTIC = TileHeuristic()

# Boards with the number of moves of their best solution
const BOARDS = [
  48 => [
    1 3 5 10 15
    6 8 4 0 9
    7 18 11 13 20
    17 2 21 14 19
    16 12 22 23 24
  ],
  52 => [
    1 3 9 10 5
    6 18 8 4 15
    7 11 21 13 20
    17 2 22 14 19
    16 12 23 24 0
  ],
  60 => [
    2 3 19 8 4
    1 7 6 0 10
    16 17 12 9 5
    11 21 23 18 13
    24 14 22 20 15
  ],
]

function check(search, puzzle, best)
  res = solve(puzzle, search; heuristic = HEURISTIC)
  @assert res.status == :success && res.cost == best
  return res
end

suite = BenchmarkGroup()

for search in (astar, idastar, memory_bounded_astar), (best, table) in BOARDS
  puzzle = Puzzle24(table)
  suite[string(search)]["$best moves"] =
    @benchmarkable(check($search, $puzzle, $best), evals = 1, samples = 20, seconds = 5,)
end

suite["pattern database, 4 tiles"] =
  @benchmarkable(groupdatabase((1, 2, 6, 7)), evals = 1, samples = 20, seconds = 5)

end

BenchmarkAStarSearch24Puzzle.suite
