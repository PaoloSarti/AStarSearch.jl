module BenchmarkAStarSearchSokoban

using BenchmarkTools
using AStarSearch

push!(LOAD_PATH, joinpath(dirname(@__DIR__), "lib"))
using AStarSearchPuzzles
using AStarSearchPuzzles.SokobanPuzzle: LEVELS, matching

function check(level, pushes, search; kwargs...)
  res = solve(level, search; kwargs...)
  @assert res.status == :success && res.cost == pushes
  return res
end

suite = BenchmarkGroup()

for (i, (text, pushes)) in enumerate(zip(LEVELS, (22, 33, 31)))
  level = Sokoban(text)
  for (name, search, kwargs) in (
    ("astar", astar, (;)),
    ("astar, only the matching", astar, (; heuristic = matching(level))),
    ("anytime_astar", anytime_astar, (;)),
    ("idastar", idastar, (;)),
  )
    suite[name]["level $i"] = @benchmarkable(
      check($level, $pushes, $search; $kwargs...),
      evals = 1,
      samples = 20,
      seconds = 5,
    )
  end
end

end

BenchmarkAStarSearchSokoban.suite
