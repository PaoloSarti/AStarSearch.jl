module BenchmarkAStarSearch15Puzzle

using BenchmarkTools
using AStarSearch

# Boards with the number of moves of their best solution. They are fixed, so that different
# versions of the package solve the same problems.
const BOARDS = [
  40 => [
    1 8 2 14
    5 3 12 7
    0 4 6 15
    10 9 11 13
  ],
  42 => [
    7 2 13 8
    5 4 3 10
    9 1 6 12
    11 0 14 15
  ],
  44 => [
    5 4 3 13
    9 0 6 2
    14 7 10 8
    15 1 12 11
  ],
  46 => [
    6 9 4 3
    7 0 1 10
    14 13 2 11
    12 5 8 15
  ],
]

const GOALBOARD = [
  1 2 3 4
  5 6 7 8
  9 10 11 12
  13 14 15 0
]

# Two representations of the same problem, that expand the same states in the same order.

"""
The one of the 15-puzzle example in the documentation: a matrix for each state, with a hash
function that packs it in 64 bits.
"""
module MatrixBoard

struct State
  table::Array{Int8, 2}
end

Base.:(==)(s1::State, s2::State) = s1.table == s2.table

function Base.hash(s::State, h::UInt)
  # the whole board fits in 64 bits, 4 for each cell
  board = UInt64(0)
  for tile in s.table
    board = board << 4 | UInt64(tile)
  end
  return hash(board, h)
end

const DIRECTIONS =
  [CartesianIndex(-1, 0), CartesianIndex(1, 0), CartesianIndex(0, -1), CartesianIndex(0, 1)]

emptyposition(s::State) = findfirst(x -> x == 0, s.table)

isvalidindex(c) = (0 < c[1] < 5) && (0 < c[2] < 5)

availablemoves(e::CartesianIndex) =
  [direction for direction in DIRECTIONS if isvalidindex(e + direction)]

function move(s::State, direction::CartesianIndex)
  next = copy(s.table)
  cur = emptyposition(s)
  emptydest = cur + direction
  next[cur], next[emptydest] = next[emptydest], next[cur]
  return State(next)
end

neighbours(s::State) = map(x -> move(s, x), availablemoves(emptyposition(s)))

manhattan(c1::CartesianIndex, c2::CartesianIndex) = c1 - c2 |> x -> x.I .|> abs |> sum

function countswaps(s::State, goal::State)
  acc = 0
  for j = 1:3, i = 1:3
    if (s.table[i, j] == goal.table[i + 1, j]) && (s.table[i + 1, j] == goal.table[i, j])
      acc += 1
    end
    if (s.table[i, j] == goal.table[i, j + 1]) && (s.table[i, j + 1] == goal.table[i, j])
      acc += 1
    end
  end
  return acc
end

const GOALPOSITIONS = [CartesianIndex(fldmod1(i, 4)) for i = 1:15]

heuristic(s::State, goal::State) =
  sum(manhattan(findfirst(x -> x == i, s.table), GOALPOSITIONS[i]) for i = 1:15) +
  2countswaps(s, goal)

end # module

# The whole board in a single UInt64, 4 bits for each cell.
include(joinpath(dirname(@__DIR__), "lib", "AStarSearchPuzzles", "src", "packedboard.jl"))

function solve(
  search,
  representation,
  start,
  goal,
  moves;
  heuristic = representation.heuristic,
)
  res = search(representation.neighbours, start, goal; heuristic)
  @assert res.status == :success && res.cost == moves
  return res
end

suite = BenchmarkGroup()

for (name, representation, makestate) in
    (("matrix", MatrixBoard, MatrixBoard.State), ("packed", PackedBoard, PackedBoard.pack)),
  (moves, board) in BOARDS

  start = makestate(board)
  goal = makestate(GOALBOARD)
  suite[name]["$moves moves"] = @benchmarkable(
    solve(astar, $representation, $start, $goal, $moves),
    evals = 1,
    samples = 20,
    seconds = 5,
  )
end

# a low limit, otherwise these boards would never reach it
bounded(args...; kwargs...) = memory_bounded_astar(args...; maxstates = 10^4, kwargs...)

for (name, search, heuristic) in (
    ("packed, idastar", idastar, PackedBoard.heuristic),
    ("packed, linear conflict", astar, PackedBoard.linearconflict),
    ("packed, linear conflict, idastar", idastar, PackedBoard.linearconflict),
    ("packed, linear conflict, memory_bounded_astar", bounded, PackedBoard.linearconflict),
    ("packed, linear conflict, anytime_astar", anytime_astar, PackedBoard.linearconflict),
    (
      "packed, linear conflict, bidirectional_astar",
      bidirectional_astar,
      PackedBoard.linearconflict,
    ),
  ),
  (moves, board) in BOARDS

  start = PackedBoard.pack(board)
  goal = PackedBoard.pack(GOALBOARD)
  suite[name]["$moves moves"] = @benchmarkable(
    solve($search, PackedBoard, $start, $goal, $moves; heuristic = $heuristic),
    evals = 1,
    samples = 20,
    seconds = 5,
  )
end

end

BenchmarkAStarSearch15Puzzle.suite
