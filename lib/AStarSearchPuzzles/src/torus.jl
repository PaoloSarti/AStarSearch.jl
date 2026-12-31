# Torus puzzle
#
# A grid full of tiles, where the only move is to shift a whole row or column by one cell: the tile that
# falls off comes back on the opposite side, so the grid is like the surface of a torus.

module TorusPuzzle

using AStarSearch
using Random
import ..AStarSearchPuzzles: Puzzle, printtable
import ..AStarSearchPuzzles: goal, heuristic, moves, neighbours, showstate, start

# ---- Grid dimensions ----
const ROWS = 4
const COLS = 4
const CELLS = ROWS * COLS

# ---- State ----
# The whole grid in a single integer: cells and tiles are numbered by row from 0, and each cell
# takes the BITS needed for the number of its tile. A 4x4 grid fits in a UInt64.

const BITS = ndigits(CELLS - 1, base = 2)
@assert BITS * CELLS <= 128 "The grid doesn't fit in 128 bits"
const Board = BITS * CELLS <= 64 ? UInt64 : UInt128
const CELLMASK = Board(1) << BITS - Board(1)

tile(board::Board, cell) = (board >> (BITS * cell)) & CELLMASK

# from and to a matrix with the tiles numbered from 1
pack(grid) = sum(
  Board(grid[r + 1, c + 1] - 1) << (BITS * (r * COLS + c)) for r = 0:(ROWS - 1) for
  c = 0:(COLS - 1)
)
unpack(board::Board) =
  [Int(tile(board, (r - 1) * COLS + c - 1)) + 1 for r = 1:ROWS, c = 1:COLS]

# ---- Goal state ----
# Goal: grid[i,j] = (i-1)*COLS + j
const GOAL_STATE = pack(reshape(1:CELLS, COLS, ROWS)')

# ---- Moves ----
# A move shifts an entire row (left/right) or column (up/down) cyclically.

const ROWMASK = sum(CELLMASK << (BITS * c) for c = 0:(COLS - 1))
const COLMASK = sum(CELLMASK << (BITS * COLS * r) for r = 0:(ROWS - 1))

# Shift the `n` cells selected by `mask`, that are `width` bits apart, towards the first one or
# towards the last one. The cell at the end wraps around.
function shiftback(board::Board, mask, width, n)
  line = board & mask
  return (board & ~mask) | (((line >> width) | (line << ((n - 1) * width))) & mask)
end

function shiftforward(board::Board, mask, width, n)
  line = board & mask
  return (board & ~mask) | (((line << width) | (line >> ((n - 1) * width))) & mask)
end

left(board, i) = shiftback(board, ROWMASK << (BITS * COLS * (i - 1)), BITS, COLS)
right(board, i) = shiftforward(board, ROWMASK << (BITS * COLS * (i - 1)), BITS, COLS)
up(board, j) = shiftback(board, COLMASK << (BITS * (j - 1)), BITS * COLS, ROWS)
down(board, j) = shiftforward(board, COLMASK << (BITS * (j - 1)), BITS * COLS, ROWS)

function nextstates(board::Board)
  states = Vector{Board}(undef, 2 * (ROWS + COLS))
  for i = 1:ROWS
    states[2i - 1] = left(board, i)
    states[2i] = right(board, i)
  end
  for j = 1:COLS
    states[2ROWS + 2j - 1] = up(board, j)
    states[2ROWS + 2j] = down(board, j)
  end
  return states
end

# ---- Heuristic ----
# Pattern tables: for a group of 4 tiles, the cheapest way to bring them to their goal cells
# ignoring all the others, for every position they can be in.
#
# The cost of a move is split among the tiles it moves, so that the costs of groups without
# tiles in common can be added without counting a move twice. It is counted in units of
# 1 / MOVECOST moves to only use integers: a row shift moves COLS tiles, a column shift ROWS.
const MOVECOST = lcm(ROWS, COLS)

# Cell reached from `cell` by shifting a row (or a column) by one step
function shiftedcell(cell, isrow, line, step)
  row, col = divrem(cell, COLS)
  if isrow
    return row == line ? row * COLS + mod(col + step, COLS) : cell
  end
  return col == line ? mod(row + step, ROWS) * COLS + col : cell
end

const SHIFTS = [
  (isrow, line, step) for isrow in (true, false) for line = 0:((isrow ? ROWS : COLS) - 1)
  for step in (-1, 1)
]

# The cells of the tiles of a group after each shift. They are in a tuple, to not allocate a vector
# for each one of the positions
patternshifts(cells) = (map(cell -> shiftedcell(cell, shift...), cells) for shift in SHIFTS)

# A tile that is still in its row was moved by a row shift
function patterncost(from, to)
  return sum(map(from, to) do a, b
    a == b && return 0
    return MOVECOST ÷ (a ÷ COLS == b ÷ COLS ? COLS : ROWS)
  end)
end

# Position in the table for the cells where the tiles of a group are
patternindex(cells) = foldl((index, cell) -> index << BITS | Int(cell), cells; init = 0) + 1

# In the goal each tile is in the cell with its same number
patterntable(tiles::Tuple) = PatternDatabase(
  patternshifts,
  tiles;
  index = patternindex,
  size = 1 << (BITS * length(tiles)),
  cost = patterncost,
)

# Different ways to split all the tiles in groups of 4: by row, by column and, if the sides are
# even, in 2x2 blocks starting from each of the 4 possible corners
function groupings()
  bygroup(tiles) = Tuple.(Iterators.partition(tiles, 4))
  cell(r, c) = mod(r, ROWS) * COLS + mod(c, COLS)
  res = [
    bygroup([cell(r, c) for r = 0:(ROWS - 1) for c = 0:(COLS - 1)]),
    bygroup([cell(r, c) for c = 0:(COLS - 1) for r = 0:(ROWS - 1)]),
  ]
  if iseven(ROWS) && iseven(COLS)
    for r0 = 0:1, c0 = 0:1
      blocks = [
        (cell(r, c), cell(r, c + 1), cell(r + 1, c), cell(r + 1, c + 1)) for
        r = r0:2:(ROWS - 1 + r0) for c = c0:2:(COLS - 1 + c0)
      ]
      push!(res, blocks)
    end
  end
  return res
end

const TABLES =
  [[(tiles, patterntable(tiles)) for tiles in groups] for groups in groupings()]

# The opposite of the board: the cell of each tile
function tilecells(board::Board)
  cells = zero(Board)
  for cell = 0:(CELLS - 1)
    cells |= Board(cell) << (BITS * tile(board, cell))
  end
  return cells
end

# Sum the tables of the groups, and keep the best among the different ways to split the tiles.
# Admissible and consistent, but only for GOAL_STATE, that the tables are made for.
function torusheuristic(board::Board, goal::Board)
  cells = tilecells(board)
  best = 0
  for groups in TABLES
    total = 0
    for (tiles, table) in groups
      total += table(map(t -> tile(cells, t), tiles))
    end
    best = max(best, total)
  end
  return cld(best, MOVECOST)
end

# ---- Puzzle ----

"""
    Torus(grid::AbstractMatrix)
    Torus(shuffles::Integer; rng = Random.default_rng())

The torus puzzle: put in order the tiles from 1 to 16 of a 4x4 grid, by shifting a whole row or column
by one cell. The tile that falls off comes back on the opposite side. The grid can be a matrix, or the
solved one after some random moves.

The states are grids packed in a `UInt64`, and the heuristic is made of pattern databases. A move is a
string such as `"row 1 left"` or `"column 3 down"`.
"""
struct Torus <: Puzzle
  board::Board
  # a number alone would be ambiguous: the shuffles or a packed grid
  global packedpuzzle(board::Board) = new(board)
end

function Torus(grid::AbstractMatrix)
  size(grid) == (ROWS, COLS) && sort(vec(grid)) == 1:CELLS || throw(
    ArgumentError("expected a $(ROWS)x$COLS matrix with the numbers from 1 to $CELLS"),
  )
  return packedpuzzle(pack(grid))
end

function Torus(shuffles::Integer; rng = Random.default_rng())
  board = GOAL_STATE
  for _ = 1:shuffles
    board = rand(rng, nextstates(board))
  end
  return packedpuzzle(board)
end

# The names of the moves, in the same order as the ones of `nextstates`
const MOVENAMES = [
  ["row $i $direction" for i = 1:ROWS for direction in ("left", "right")]
  ["column $j $direction" for j = 1:COLS for direction in ("up", "down")]
]

start(puzzle::Torus) = puzzle.board
goal(::Torus) = GOAL_STATE
neighbours(::Torus, board) = nextstates(board)
heuristic(::Torus) = torusheuristic

moves(::Torus, path) =
  [MOVENAMES[findfirst(==(b), nextstates(a))] for (a, b) in zip(path, path[2:end])]

showstate(io::IO, ::Torus, board) = printtable(io, unpack(board))

end # module
