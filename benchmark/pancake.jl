module BenchmarkAStarSearchPancake

using BenchmarkTools
using AStarSearch

module PancakeExample
include(joinpath(dirname(@__DIR__), "examples", "pancake.jl"))
end

using .PancakeExample: effort, flips, flipsize, pack, sortedstack

# Fixed stacks with the cost of their best solution: flipping more pancakes costs more
const STACKS = [
  44 => [9, 10, 4, 3, 7, 2, 8, 1, 5, 6],
  51 => [4, 7, 10, 2, 3, 5, 6, 9, 1, 8],
  60 => [4, 7, 10, 2, 11, 5, 6, 9, 1, 8, 3, 12],
]

function solve(search, start, best; weight)
  goal = sortedstack(length(PancakeExample.unpack(start)))
  res = search(flips, start, goal; heuristic = effort, cost = flipsize, weight)
  @assert res.status == :success && best <= res.cost <= weight * best
  @assert search != anytime_astar || res.cost == best
  return res
end

suite = BenchmarkGroup()

for (name, search, weight) in (
    ("astar", astar, 1),
    ("astar, weight 2", astar, 2),
    ("anytime_astar", anytime_astar, 3),
    ("bidirectional_astar", bidirectional_astar, 1),
  ),
  (best, sizes) in STACKS

  start = pack(sizes)
  suite[name]["$(length(sizes)) pancakes, cost $best"] = @benchmarkable(
    solve($search, $start, $best; weight = $weight),
    evals = 1,
    samples = 20,
    seconds = 5,
  )
end

end

BenchmarkAStarSearchPancake.suite
