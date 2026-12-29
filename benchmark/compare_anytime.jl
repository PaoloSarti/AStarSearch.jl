# Compares `anytime_astar` with the AnytimeWeightedAStar.jl package: the costs of the paths on random
# graphs, then the 15 puzzle with a limited time and without a limit. It takes about 2 minutes.
# Usage: julia benchmark/compare_anytime.jl

using Pkg
Pkg.activate(mktempdir())
Pkg.develop(PackageSpec(path = joinpath(@__DIR__, "..")))
Pkg.add(["AnytimeWeightedAStar", "Random"])

using AStarSearch
using Random
import AnytimeWeightedAStar
using AnytimeWeightedAStar: SearchProblem

include("packedboard.jl")

# The same functions that `anytime_astar` takes, as a problem of the other package
struct Problem{TState, N, H, C} <: SearchProblem.AbstractSearchProblem{TState, Nothing}
  start::TState
  goal::TState
  neighbours::N
  heuristic::H
  cost::C
end

SearchProblem.start_state(p::Problem) = p.start
SearchProblem.goal_test(p::Problem{TState}, state::TState) where {TState} = state == p.goal
SearchProblem.successors(p::Problem{TState}, state::TState) where {TState} =
  Iterators.map(next -> (next, nothing), p.neighbours(state))
SearchProblem.heuristic(p::Problem{TState}, state::TState) where {TState} =
  Float64(p.heuristic(state, p.goal))
SearchProblem.cost(p::Problem{TState}, a::TState, ::Nothing, b::TState) where {TState} =
  Float64(p.cost(a, b))

# Both return the cost, infinite if there is no path, and the expanded states
function ours(neighbours, start, goal; heuristic, cost = defaultcost, timeout = Inf)
  res = anytime_astar(neighbours, start, goal; heuristic, cost, timeout)
  return res.status == :success ? Float64(res.cost) : Inf, res.closedsetsize
end

function theirs(neighbours, start, goal; heuristic, cost = defaultcost, timeout = Inf)
  problem = Problem(start, goal, neighbours, heuristic, cost)
  weights = [3.0, 2.0, 1.5, 1.0] # used one after the other, each time a better path is found
  res = AnytimeWeightedAStar.awastar_search_with_scheduled_weights(
    problem,
    weights,
    timeout,
    typemax(Int),
  )
  return res.solution_cost, res.nodes_expended
end

const SEARCHES = ("AStarSearch" => ours, "AnytimeWeightedAStar" => theirs)

function comparecosts(graphs)
  rng = MersenneTwister(1)
  wrong = zeros(Int, length(SEARCHES))
  for _ = 1:graphs
    n = rand(rng, 4:10)
    weights = [rand(rng) < 0.35 ? rand(rng, 1:9) : 0 for _ = 1:n, _ = 1:n]
    neighbours(i) = findall(>(0), weights[i, :])
    cost(a, b) = weights[a, b]
    # without a heuristic `astar` is the Dijkstra algorithm
    best = map(1:n) do i
      res = astar(neighbours, i, n; cost)
      return res.status == :success ? res.cost : nothing
    end
    # random underestimates, usually inconsistent
    h = [isnothing(b) ? rand(rng, 0:50) : rand(rng, 0:b) for b in best]
    for (i, (_, search)) in enumerate(SEARCHES)
      found, _ = search(neighbours, 1, n; heuristic = (s, _) -> h[s], cost)
      wrong[i] += found != something(best[1], Inf)
    end
  end
  for (i, (name, _)) in enumerate(SEARCHES)
    println("$name: wrong cost on $(wrong[i]) of $graphs random graphs")
  end
  return nothing
end

const GOAL = PackedBoard.pack([1 2 3 4; 5 6 7 8; 9 10 11 12; 13 14 15 0])

function shuffled(seed, moves)
  rng = MersenneTwister(seed)
  board = GOAL
  for _ = 1:moves
    board = rand(rng, PackedBoard.neighbours(board))
  end
  return board
end

solve(search, board; timeout = Inf) = search(
  PackedBoard.neighbours,
  board,
  GOAL;
  heuristic = PackedBoard.linearconflict,
  timeout,
)

function comparepuzzles()
  boards = [shuffled(seed, 1000) for seed = 1:10]
  best = [
    astar(PackedBoard.neighbours, b, GOAL; heuristic = PackedBoard.linearconflict).cost
    for b in boards
  ]
  for (_, search) in SEARCHES
    solve(search, shuffled(1, 60)) # compile it
  end

  for timeout in (0.01, 0.1, 1.0), (name, search) in SEARCHES
    ratios = map(boards, best) do board, moves
      GC.gc()
      return solve(search, board; timeout)[1] / moves
    end
    found = filter(isfinite, ratios)
    average = round(sum(found) / length(found), digits = 3)
    println("$timeout s, $name: solved $(length(found)), $average times the best cost")
  end

  # the ones that don't take too long
  for i in (2, 3, 6, 10), (name, search) in SEARCHES
    GC.gc()
    elapsed = @elapsed (cost, expanded) = solve(search, boards[i])
    @assert cost == best[i]
    println("$(best[i]) moves, $name: $(round(elapsed, digits = 2)) s, $expanded states")
  end
  return nothing
end

comparecosts(10_000)
comparepuzzles()
