module BenchmarkAStarSearchHanoi

using BenchmarkTools
using AStarSearch

module HanoiExample
include(joinpath(dirname(@__DIR__), "examples", "hanoi.jl"))
end

using .HanoiExample: firstpeg, hanoiheuristic, hanoimoves, lastpeg

function solve(search, discs, heuristic, moves)
  res = search(s -> hanoimoves(s, discs), firstpeg(discs), lastpeg(discs); heuristic)
  @assert res.status == :success && res.cost == moves
  return res
end

suite = BenchmarkGroup()

for (discs, moves) in ((8, 33), (10, 49))
  suite["bidirectional_astar, no heuristic"]["$discs discs"] = @benchmarkable(
    solve(bidirectional_astar, $discs, defaultheuristic, $moves),
    evals = 1,
    samples = 20,
    seconds = 5,
  )
end

for search in (astar, anytime_astar, bidirectional_astar),
  (discs, moves) in ((8, 33), (10, 49))
  # the tables are computed once, they aren't part of the benchmark
  heuristic = hanoiheuristic(discs)
  suite["$search"]["$discs discs"] = @benchmarkable(
    solve($search, $discs, $heuristic, $moves),
    evals = 1,
    samples = 20,
    seconds = 5,
  )
end

end

BenchmarkAStarSearchHanoi.suite
