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

function Base.hash(s::State)
  h = UInt64(0)
  for j = 1:4, i = 1:4
    h += s.table[i, j]
    h <<= 4
  end
  return h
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

"""
The whole board in a single UInt64, 4 bits for each cell.
"""
module PackedBoard

# cells are numbered by row from 0 to 15
tile(board::UInt64, cell) = (board >> 4cell) % Int & 0xf

pack(table) =
  sum(UInt64(table[row + 1, col + 1]) << 4(4row + col) for row = 0:3 for col = 0:3)

function emptycell(board::UInt64)
  cell = 0
  while tile(board, cell) != 0
    cell += 1
  end
  return cell
end

function neighbours(board::UInt64)
  empty = emptycell(board)
  row, col = divrem(empty, 4)
  # the tile in `cell` goes to the empty cell, whose bits are all 0
  function move(cell)
    moved = UInt64(tile(board, cell))
    return board - (moved << 4cell) + (moved << 4empty)
  end
  states = UInt64[]
  sizehint!(states, 4)
  row > 0 && push!(states, move(empty - 4))
  row < 3 && push!(states, move(empty + 4))
  col > 0 && push!(states, move(empty - 1))
  col < 3 && push!(states, move(empty + 1))
  return states
end

# Manhattan distance, plus 2 for each pair of neighbour tiles that have to be swapped
function heuristic(board::UInt64, goal)
  distance = 0
  for cell = 0:15
    t = tile(board, cell)
    t == 0 && continue
    row, col = divrem(cell, 4)
    goalrow, goalcol = divrem(t - 1, 4)
    distance += abs(row - goalrow) + abs(col - goalcol)
    if row < 3 && col < 3
      if t == cell + 5 && tile(board, cell + 4) == cell + 1
        distance += 2
      end
      if t == cell + 2 && tile(board, cell + 1) == cell + 1
        distance += 2
      end
    end
  end
  return distance
end

end # module

function solve(search, representation, start, goal, moves)
  res = search(representation.neighbours, start, goal; heuristic = representation.heuristic)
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

for (moves, board) in BOARDS
  start = PackedBoard.pack(board)
  goal = PackedBoard.pack(GOALBOARD)
  suite["packed, idastar"]["$moves moves"] = @benchmarkable(
    solve(idastar, PackedBoard, $start, $goal, $moves),
    evals = 1,
    samples = 20,
    seconds = 5,
  )
end

end

BenchmarkAStarSearch15Puzzle.suite
