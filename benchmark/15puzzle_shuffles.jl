# Counts how many shuffled 15-puzzles `astar` solves before a timeout.
# Usage: julia --project=<environment with AStarSearch and BenchmarkTools> \
#   benchmark/15puzzle_shuffles.jl [timeout in seconds] [puzzles for each number of moves]
#
# Searches can use a few GB of memory with a timeout of 10 seconds.

using AStarSearch
using Random

include("15puzzle.jl")
using .BenchmarkAStarSearch15Puzzle: GOALBOARD, PackedBoard

function shuffled(rng, moves)
  board = PackedBoard.pack(GOALBOARD)
  for _ = 1:moves
    board = rand(rng, PackedBoard.neighbours(board))
  end
  return board
end

function solveshuffled(moves, puzzles, timeout)
  goal = PackedBoard.pack(GOALBOARD)
  solved = 0
  expanded = 0
  elapsed = 0.0
  for seed = 1:puzzles
    start = shuffled(MersenneTwister(seed), moves)
    GC.gc()
    elapsed += @elapsed res = astar(
      PackedBoard.neighbours,
      start,
      goal;
      heuristic = PackedBoard.heuristic,
      timeout,
    )
    solved += res.status == :success
    expanded += res.closedsetsize
  end
  println(
    "$moves moves: solved $solved of $puzzles in $(round(elapsed, digits = 1)) s, ",
    "$(round(Int, expanded / elapsed)) states/s",
  )
  return nothing
end

timeout = parse(Float64, get(ARGS, 1, "10"))
puzzles = parse(Int, get(ARGS, 2, "10"))
for moves in (100, 200, 1000)
  solveshuffled(moves, puzzles, timeout)
end
