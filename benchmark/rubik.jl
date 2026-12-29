module BenchmarkAStarSearchRubik

using BenchmarkTools
using AStarSearch

module RubikExample
include(joinpath(dirname(@__DIR__), "examples", "rubik.jl"))
end

using .RubikExample: CubeHeuristic, EDGETURNS, SOLVED
using .RubikExample: apply, neighbours, piecesdatabase

const HEURISTIC = CubeHeuristic(5, 5)

# Scrambles with the number of turns of their best solution
const CUBES = [
  10 => "R' D F' R2 B F' U' L2 U2 D2",
  11 => "L2 U L F' L2 U B' F D' B F'",
  12 => "L2 U L F' L2 U B' F D' B F' U'",
]

function solve(search, start, best)
  res = search(neighbours, start, SOLVED; heuristic = HEURISTIC)
  @assert res.status == :success && res.cost == best
  return res
end

suite = BenchmarkGroup()

for search in (astar, idastar, memory_bounded_astar, bidirectional_astar),
  (best, turns) in CUBES

  start = apply(SOLVED, turns)
  suite[string(search)]["$best turns"] =
    @benchmarkable(solve($search, $start, $best), evals = 1, samples = 20, seconds = 5,)
end

suite["pattern database, 4 edges"] = @benchmarkable(
  piecesdatabase(EDGETURNS, 1, Val(2), Val(4)),
  evals = 1,
  samples = 20,
  seconds = 5,
)

end

BenchmarkAStarSearchRubik.suite
