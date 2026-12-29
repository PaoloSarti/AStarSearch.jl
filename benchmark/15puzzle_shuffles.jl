# Counts how many shuffled 15-puzzles `astar`, `parallel_astar`, `idastar`, `parallel_idastar`, `memory_bounded_astar`, `anytime_astar` and `bidirectional_astar` solve before a timeout.
# `anytime_astar` can find a path without being sure that it is the best one: "best" counts only the
# ones that are.
# Usage: julia --project=<environment with AStarSearch and BenchmarkTools> \
#   benchmark/15puzzle_shuffles.jl [timeout in seconds] [puzzles for each number of moves] [astar|parallel_astar|idastar|parallel_idastar|memory_bounded_astar|anytime_astar|bidirectional_astar] \
#   [linearconflict|swaps]
#
# `parallel_astar` and `parallel_idastar` need `--threads=auto`, or the number of threads to use.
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
  best = 0
  expanded = 0
  elapsed = 0.0
  for seed = 1:puzzles
    start = shuffled(MersenneTwister(seed), moves)
    GC.gc()
    elapsed +=
      @elapsed res = search(PackedBoard.neighbours, start, goal; heuristic, timeout)
    solved += res.status == :success
    best += res.status == :success && (!(res isa AnytimeAStarResult) || res.bound == 1)
    expanded += res.closedsetsize
  end
  println(
    "$search, $moves moves: solved $solved of $puzzles ($best best) ",
    "in $(round(elapsed, digits = 1)) s, ",
    "$(round(Int, expanded / elapsed)) states/s",
  )
  return nothing
end

timeout = parse(Float64, get(ARGS, 1, "10"))
puzzles = parse(Int, get(ARGS, 2, "10"))
searches = filter(
  s -> length(ARGS) < 3 || string(s) == ARGS[3],
  [
    astar,
    parallel_astar,
    idastar,
    parallel_idastar,
    memory_bounded_astar,
    anytime_astar,
    bidirectional_astar,
  ],
)
isempty(searches) && error("unknown algorithm: $(ARGS[3])")
heuristic =
  Dict("linearconflict" => PackedBoard.linearconflict, "swaps" => PackedBoard.heuristic)[get(
    ARGS,
    4,
    "linearconflict",
  )]
# compile everything before measuring, a short timeout would end in the meantime
for search in searches
  start = shuffled(MersenneTwister(1), 20)
  search(PackedBoard.neighbours, start, PackedBoard.pack(GOALBOARD); heuristic, timeout)
end
for moves in (100, 200, 1000), search in searches
  solveshuffled(search, heuristic, moves, puzzles, timeout)
end
println("Peak memory: $(round(Int, Sys.maxrss() / 2^20)) MB")
