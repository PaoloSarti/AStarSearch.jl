# Counts how many shuffled 15-puzzles `astar` and `idastar` solve before a timeout.
# Usage: julia --project=<environment with AStarSearch and BenchmarkTools> \
#   benchmark/15puzzle_shuffles.jl [timeout in seconds] [puzzles for each number of moves] [astar|idastar] \
#   [linearconflict|swaps]
#
# `astar` can use a few GB of memory with a timeout of 10 seconds. The peak memory printed at the
# end is the one of the whole process: run one algorithm at a time to compare it.
#
# `linearconflict` (the default) is the heuristic of the comparison with Node and Python, `swaps` is
# a simpler and weaker one.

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

function solveshuffled(search, heuristic, moves, puzzles, timeout)
  goal = PackedBoard.pack(GOALBOARD)
  solved = 0
  expanded = 0
  elapsed = 0.0
  for seed = 1:puzzles
    start = shuffled(MersenneTwister(seed), moves)
    GC.gc()
    elapsed +=
      @elapsed res = search(PackedBoard.neighbours, start, goal; heuristic, timeout)
    solved += res.status == :success
    expanded += res.closedsetsize
  end
  println(
    "$search, $moves moves: solved $solved of $puzzles in $(round(elapsed, digits = 1)) s, ",
    "$(round(Int, expanded / elapsed)) states/s",
  )
  return nothing
end

timeout = parse(Float64, get(ARGS, 1, "10"))
puzzles = parse(Int, get(ARGS, 2, "10"))
searches =
  length(ARGS) < 3 ? (astar, idastar) :
  (Dict("astar" => astar, "idastar" => idastar)[ARGS[3]],)
heuristic =
  Dict("linearconflict" => PackedBoard.linearconflict, "swaps" => PackedBoard.heuristic)[get(
    ARGS,
    4,
    "linearconflict",
  )]
for moves in (100, 200, 1000), search in searches
  solveshuffled(search, heuristic, moves, puzzles, timeout)
end
println("Peak memory: $(round(Int, Sys.maxrss() / 2^20)) MB")
