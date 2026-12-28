module BenchmarkAStarSearchDenseGraph

using BenchmarkTools
using AStarSearch

# Shortest paths in complete graphs, the opposite of the 15-puzzle: there are few states with many
# neighbours, and most of the work is finding cheaper paths to states that are already open.

# With random weights. The goal is the state that is furthest from the start, so that all of
# them are expanded.
const RANDOM_GRAPHS = [ # number of nodes, goal, cost of the best path
  (300, 76, 36681),
  (1000, 487, 15058),
  (3000, 2844, 6823),
]

# With the square of the difference between the two nodes as the cost. This is the worst case:
# the best path visits all the nodes in order, and each expansion finds cheaper paths to all the
# following ones.
const SQUARES_GRAPHS = [300, 1000, 3000]

squarescost(i, j) = (i - j)^2

"""
Symmetric matrix of weights from 1 to 1000000. They come from the "minimal standard" random
number generator, that is easy to replicate in other languages, to compare them on the same graph.
"""
function weightmatrix(n)
  weights = zeros(Int64, n, n)
  x = 1
  for i = 1:n, j = (i + 1):n
    x = x * 48271 % 2147483647
    weights[i, j] = weights[j, i] = 1 + x % 1000000
  end
  return weights
end

function solve(cost, n, goal, bestcost)
  res = astar(_ -> 1:n, 1, goal; cost)
  @assert res.status == :success && res.cost == bestcost
  return res
end

function solverandom(weights, goal, bestcost)
  # the matrix is symmetric, and Julia stores it by column: this order reads contiguous memory
  return solve((i, j) -> weights[j, i], size(weights, 1), goal, bestcost)
end

suite = BenchmarkGroup()

for (n, goal, bestcost) in RANDOM_GRAPHS
  suite["random"]["$n nodes"] = @benchmarkable(
    solverandom(weights, $goal, $bestcost),
    setup = (weights = weightmatrix($n)),
    evals = 1,
    samples = 20,
    seconds = 5,
  )
end

for n in SQUARES_GRAPHS
  suite["squares"]["$n nodes"] =
    @benchmarkable(solve(squarescost, $n, $n, $n - 1), evals = 1, samples = 20, seconds = 5)
end

end

BenchmarkAStarSearchDenseGraph.suite
