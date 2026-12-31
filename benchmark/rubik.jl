module BenchmarkAStarSearchRubik

using BenchmarkTools
using AStarSearch

push!(LOAD_PATH, joinpath(dirname(@__DIR__), "lib"))
using AStarSearchPuzzles
using AStarSearchPuzzles.RubikPuzzle: CubeHeuristic, EDGETURNS, piecesdatabase

const HEURISTIC = CubeHeuristic(5, 5)

# Scrambles with the number of turns of their best solution
const CUBES = [
  10 => "R' D F' R2 B F' U' L2 U2 D2",
  11 => "L2 U L F' L2 U B' F D' B F'",
  12 => "L2 U L F' L2 U B' F D' B F' U'",
]

function check(search, puzzle, best)
  res = solve(puzzle, search; heuristic = HEURISTIC)
  @assert res.status == :success && res.cost == best
  return res
end

suite = BenchmarkGroup()

for search in (astar, idastar, memory_bounded_astar, bidirectional_astar),
  (best, turns) in CUBES

  puzzle = RubiksCube(turns)
  suite[string(search)]["$best turns"] =
    @benchmarkable(check($search, $puzzle, $best), evals = 1, samples = 20, seconds = 5,)
end

suite["pattern database, 4 edges"] = @benchmarkable(
  piecesdatabase(EDGETURNS, 1, Val(2), Val(4)),
  evals = 1,
  samples = 20,
  seconds = 5,
)

end

BenchmarkAStarSearchRubik.suite
