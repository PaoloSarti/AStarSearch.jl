module BenchmarkAStarSearchHanoi

using BenchmarkTools
using AStarSearch

push!(LOAD_PATH, joinpath(dirname(@__DIR__), "lib"))
using AStarSearchPuzzles

function check(search, discs, heuristic, moves)
  res = solve(Hanoi(discs), search; heuristic)
  @assert res.status == :success && res.cost == moves
  return res
end

suite = BenchmarkGroup()

for (discs, moves) in ((8, 33), (10, 49))
  suite["bidirectional_astar, no heuristic"]["$discs discs"] = @benchmarkable(
    check(bidirectional_astar, $discs, defaultheuristic, $moves),
    evals = 1,
    samples = 20,
    seconds = 5,
  )
end

for search in (astar, anytime_astar, bidirectional_astar),
  (discs, moves) in ((8, 33), (10, 49))
  # the tables are computed once, they aren't part of the benchmark
  heuristic = AStarSearchPuzzles.heuristic(Hanoi(discs))
  suite["$search"]["$discs discs"] = @benchmarkable(
    check($search, $discs, $heuristic, $moves),
    evals = 1,
    samples = 20,
    seconds = 5,
  )
end

end

BenchmarkAStarSearchHanoi.suite
