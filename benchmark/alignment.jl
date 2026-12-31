module BenchmarkAStarSearchAlignment

using BenchmarkTools
using AStarSearch

push!(LOAD_PATH, joinpath(dirname(@__DIR__), "lib"))
using AStarSearchPuzzles
using AStarSearchPuzzles.AlignmentPuzzle: GLOBINS, previouscolumns, tripleheuristic

# How many proteins, the penalty of a gap and the cost of the best alignment
const ALIGNMENTS = [(6, 8, 24412), (8, 8, 44335), (6, 4, 23820), (8, 5, 43596)]

function check(search, problem, heuristic, best; weight = 1, kwargs...)
  res = solve(problem, search; heuristic, weight, kwargs...)
  @assert res.status == :success && best <= res.cost <= weight * best
  @assert search != anytime_astar || res.cost == best
  return res
end

suite = BenchmarkGroup()

for (count, gap, best) in ALIGNMENTS
  problem = Alignment(last.(GLOBINS[1:count]); gap)
  heuristic = tripleheuristic(problem)
  predecessors = cell -> previouscolumns(problem, cell)
  name = "$count proteins, gap $gap"
  for (search, search_name, kwargs) in (
    (astar, "astar", (;)),
    (astar, "astar, weight 1.01", (; weight = 1.01)),
    (anytime_astar, "anytime_astar, weight 1.02", (; weight = 1.02)),
    (bidirectional_astar, "bidirectional_astar", (; predecessors)),
  )
    suite[search_name][name] = @benchmarkable(
      check($search, $problem, $heuristic, $best; $kwargs...),
      evals = 1,
      samples = 20,
      seconds = 5,
    )
  end
  suite["tables of the heuristic"][name] =
    @benchmarkable(tripleheuristic($problem), evals = 1, samples = 20, seconds = 5)
end

end

BenchmarkAStarSearchAlignment.suite
