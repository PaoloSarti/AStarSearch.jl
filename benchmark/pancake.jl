module BenchmarkAStarSearchPancake

using BenchmarkTools
using AStarSearch

push!(LOAD_PATH, joinpath(dirname(@__DIR__), "lib"))
using AStarSearchPuzzles

# Fixed stacks with the cost of their best solution: flipping more pancakes costs more
const STACKS = [
  44 => [9, 10, 4, 3, 7, 2, 8, 1, 5, 6],
  51 => [4, 7, 10, 2, 3, 5, 6, 9, 1, 8],
  60 => [4, 7, 10, 2, 11, 5, 6, 9, 1, 8, 3, 12],
]

function check(search, puzzle, best; weight)
  res = solve(puzzle, search; weight)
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

  puzzle = Pancakes(sizes; effort = true)
  suite[name]["$(length(sizes)) pancakes, cost $best"] = @benchmarkable(
    check($search, $puzzle, $best; weight = $weight),
    evals = 1,
    samples = 20,
    seconds = 5,
  )
end

end

BenchmarkAStarSearchPancake.suite
