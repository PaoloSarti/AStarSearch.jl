module BenchmarkAStarSearchSokoban

using BenchmarkTools
using AStarSearch

module SokobanExample
include(joinpath(dirname(@__DIR__), "examples", "sokoban.jl"))
end

using .SokobanExample: LEVELS, Level, matching, solvesokoban

function solve(level, pushes; kwargs...)
  res = solvesokoban(level; kwargs...)
  @assert res.status == :success && res.cost == pushes
  return res
end

suite = BenchmarkGroup()

for (i, (text, pushes)) in enumerate(zip(LEVELS, (22, 33, 31)))
  level = Level(text)
  for (name, kwargs) in (
    ("astar", (;)),
    ("astar, only the matching", (; heuristic = matching)),
    ("anytime_astar", (; search = anytime_astar)),
    ("idastar", (; search = idastar)),
  )
    suite[name]["level $i"] = @benchmarkable(
      solve($level, $pushes; $kwargs...),
      evals = 1,
      samples = 20,
      seconds = 5,
    )
  end
end

end

BenchmarkAStarSearchSokoban.suite
