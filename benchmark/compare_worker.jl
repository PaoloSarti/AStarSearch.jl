# Solves one problem for compare.jl.
# Usage: julia compare_worker.jl <library> <timeout in seconds> <kind> <data>...
# Prints: status, cost, expanded states, median seconds, peak memory in bytes

using AStarSearch
using Statistics

include("collatz.jl")
include("15puzzle.jl")
include("densegraph.jl")

# One function for each kind of problem: a variable assigned in more branches of the same function
# and used in a closure would be boxed, making the closure much slower.

function collatz(data)
  (; neighbours, heuristic) = BenchmarkAStarSearchCollatz
  return (neighbours, data[1], 1, (; heuristic))
end

function puzzle(data)
  (; neighbours, linearconflict, pack) = BenchmarkAStarSearch15Puzzle.PackedBoard
  start = pack(permutedims(reshape(data, 4, 4)))
  return (
    neighbours,
    start,
    pack(BenchmarkAStarSearch15Puzzle.GOALBOARD),
    (; heuristic = linearconflict),
  )
end

function densegraph(data)
  n, goal = data
  weights = BenchmarkAStarSearchDenseGraph.weightmatrix(n)
  # see `solverandom` in densegraph.jl for the order of the indexes
  return (_ -> 1:n, 1, goal, (; cost = (i, j) -> weights[j, i]))
end

function squaresgraph(data)
  n = data[1]
  return (_ -> 1:n, 1, n, (; cost = BenchmarkAStarSearchDenseGraph.squarescost))
end

const PROBLEMS = Dict(
  "collatz" => collatz,
  "15puzzle" => puzzle,
  "densegraph" => densegraph,
  "squaresgraph" => squaresgraph,
)

function run(timeout, neighbours, start, goal, options)
  # the first call includes the compilation
  astar(neighbours, start, goal; timeout = min(timeout, 1), options...)

  times = Float64[]
  local res
  while sum(times; init = 0.0) < 2
    push!(times, @elapsed res = astar(neighbours, start, goal; timeout, options...))
  end
  println(join((res.status, res.cost, res.closedsetsize, median(times), Sys.maxrss()), " "))
  return nothing
end

timeout = parse(Float64, ARGS[2])
neighbours, start, goal, options = PROBLEMS[ARGS[3]](parse.(Int, ARGS[4:end]))
run(timeout, neighbours, start, goal, options)
