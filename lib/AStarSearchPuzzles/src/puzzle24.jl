# 24 puzzle
#
# The 5x5 version of the 15 puzzle: 24 tiles and an empty cell, and the only move is to slide a
# tile into the empty cell. There are about 8 * 10^24 boards that can be solved, and a random one
# needs about 100 moves, so it takes a strong heuristic: the pattern databases.

module TwentyFourPuzzle

using AStarSearch
using Random
import ..AStarSearchPuzzles: Once, Puzzle, printtable
import ..AStarSearchPuzzles: goal, heuristic, moves, neighbours, showstate, start

# ---- State representation ----

# The whole board in a single integer, 5 bits for each cell. Cells are numbered by row from 0 to
# 24, and the empty one contains 0
const Board = UInt128

const SIDE = 5
const CELLS = SIDE^2

tile(board::Board, cell) = (board >> 5cell) % Int & 0x1f

pack(table) = sum(
  Board(table[row, col]) << 5(SIDE * (row - 1) + col - 1) for row = 1:SIDE, col = 1:SIDE
)

unpack(board::Board) =
  [tile(board, SIDE * (row - 1) + col - 1) for row = 1:SIDE, col = 1:SIDE]

# tile t goes in cell t - 1, and the empty cell is the last one
const GOAL = pack(permutedims(reshape([1:(CELLS - 1); 0], SIDE, SIDE)))

# ---- Moves ----

# The cells next to another one
function adjacentcells(cell)
  row, col = divrem(cell, SIDE)
  adjacent = Int[]
  row > 0 && push!(adjacent, cell - SIDE)
  row < SIDE - 1 && push!(adjacent, cell + SIDE)
  col > 0 && push!(adjacent, cell - 1)
  col < SIDE - 1 && push!(adjacent, cell + 1)
  return adjacent
end

const ADJACENT = map(adjacentcells, 0:(CELLS - 1))

function emptycell(board::Board)
  cell = 0
  while tile(board, cell) != 0
    cell += 1
  end
  return cell
end

function nextboards(board::Board)
  empty = emptycell(board)
  # the tile in `cell` goes to the empty cell, whose bits are all 0
  function move(cell)
    moved = Board(tile(board, cell))
    return board - (moved << 5cell) + (moved << 5empty)
  end
  return map(move, ADJACENT[empty + 1])
end

# ---- Pattern databases ----

# The pattern of a group of tiles is the cells where they are, and where the empty cell can go
# without moving them, ignoring all the other tiles. Sets of cells have a bit for each one
const ALLCELLS = UInt32(2^CELLS - 1)
const FIRSTCOLUMN = reduce(|, UInt32(1) << (SIDE * row) for row = 0:(SIDE - 1))
const LASTCOLUMN = FIRSTCOLUMN << (SIDE - 1)

cellbit(cell) = UInt32(1) << cell
freecells(cells) = ALLCELLS & ~reduce(|, map(cellbit, cells))

# All the cells of `free` that can be reached from the ones in `region`
function expandregion(region, free)
  while true
    larger = region | region << SIDE | region >> SIDE
    larger |= (region & ~LASTCOLUMN) << 1 | (region & ~FIRSTCOLUMN) >> 1
    larger &= free
    larger == region && return region
    region = larger
  end
end

struct Pattern{N}
  cells::NTuple{N, Int8}
  region::UInt32
end

makepattern(cells, empty) =
  Pattern(Int8.(cells), expandregion(cellbit(empty), freecells(cells)))

# A tile can move to any adjacent cell that the empty one can reach
patternmoves(pattern::Pattern) = (
  makepattern(Base.setindex(pattern.cells, next % Int8, i), cell) for
  (i, cell) in pairs(pattern.cells) for
  next in ADJACENT[cell + 1] if pattern.region & cellbit(next) != 0
)

# The free cells are usually all connected, but the tiles can also split them in more regions,
# that are numbered from 0
function regionindex(pattern::Pattern)
  free = freecells(pattern.cells)
  index = 0
  while true
    lowest = free & -free
    pattern.region & lowest != 0 && return index
    free &= ~expandregion(lowest, free)
    index += 1
  end
end

# The most regions that a group can make: 2 tiles can cut off a corner, and after the third each
# one adds at most a region (checked up to 7 tiles)
maxregions(tiles) = max(tiles - 1, 2)

patternindex(pattern::Pattern{N}) where {N} =
  maxregions(N) * (permutationindex(pattern.cells, CELLS) - 1) + regionindex(pattern) + 1

# The cost only counts the moves of the tiles of the group, so the costs of groups without tiles in
# common can be added
groupdatabase(tiles::Tuple) = PatternDatabase(
  patternmoves,
  makepattern(tiles .- 1, CELLS - 1); # the goal cells
  index = patternindex,
  size = maxregions(length(tiles)) * permutationcount(length(tiles), CELLS),
)

# The more tiles are in a group the better is the estimate, but there are about 20 times more
# patterns for each tile added. These databases take about 100 MB
const GROUPS = (
  (1, 2, 3, 6, 7),
  (4, 5, 9, 10, 15),
  (8, 12, 13, 14, 18),
  (11, 16, 17, 21, 22),
  (19, 20, 23, 24),
)

# Swapping the rows and the columns of a board gives another one that needs the same moves
const MIRROREDCELL = [SIDE * col + row for row = 0:(SIDE - 1) for col = 0:(SIDE - 1)]
mirroredtile(tile) = MIRROREDCELL[tile] + 1

# The sum of the databases of some groups, that must have all the tiles exactly once. The same
# databases also estimate the mirrored board, and the result is the highest of the two sums
struct TileHeuristic{TGroups, TDatabases}
  groups::TGroups
  mirrored::TGroups
  databases::TDatabases
end

function TileHeuristic(groups = GROUPS)
  tasks = map(tiles -> Threads.@spawn(groupdatabase(tiles)), groups)
  return TileHeuristic(groups, map(tiles -> mirroredtile.(tiles), groups), fetch.(tasks))
end

# The opposite of the board: the cell of each tile
function tilecells(board::Board)
  cells = zero(Board)
  for cell = 0:(CELLS - 1)
    cells |= Board(cell) << 5tile(board, cell)
  end
  return cells
end

# The goal is always GOAL, that the databases are made for
function (heuristic::TileHeuristic)(board::Board, goal::Board = GOAL)
  cells = tilecells(board)
  function total(groups, cellof)
    empty = cellof(0)
    costs = map(groups, heuristic.databases) do tiles, database
      return database(makepattern(map(cellof, tiles), empty))
    end
    return sum(costs)
  end
  direct = total(heuristic.groups, t -> tile(cells, t))
  mirrored = total(heuristic.mirrored, t -> MIRROREDCELL[tile(cells, t) + 1])
  return max(direct, mirrored)
end

# ---- Puzzle ----

"""
    Puzzle24(table::AbstractMatrix)
    Puzzle24(shuffles::Integer; rng = Random.default_rng())

The 24 puzzle, the 5x5 version of `Puzzle15`. The board can be a matrix, where the empty cell
is 0, or the solved one after some random moves. With `astar` up to about 80 of them are usually
solved in some seconds, while most of the boards are out of reach.

The states are boards packed in a `UInt128`, and the heuristic is made of pattern databases. They take
100 MB and up to half a minute the first time, then all the puzzles use the same ones. A move is the
number of the tile that slides.

To use smaller databases, pass `heuristic = AStarSearchPuzzles.TwentyFourPuzzle.TileHeuristic(groups)`
to `solve`, with other groups of tiles.
"""
struct Puzzle24 <: Puzzle
  board::Board
  # a number alone would be ambiguous: the shuffles or a packed board
  global packedpuzzle(board::Board) = new(board)
end

function Puzzle24(table::AbstractMatrix)
  size(table) == (SIDE, SIDE) && sort(vec(table)) == 0:(CELLS - 1) ||
    throw(ArgumentError("expected a 5x5 matrix with the numbers from 0 to 24"))
  issolvable(table) || throw(ArgumentError("this board can't be solved"))
  return packedpuzzle(pack(table))
end

# Random moves from the goal, without undoing the last one
function Puzzle24(shuffles::Integer; rng = Random.default_rng())
  previous = board = GOAL
  for _ = 1:shuffles
    next = rand(rng, filter(!=(previous), nextboards(board)))
    previous, board = board, next
  end
  return packedpuzzle(board)
end

# Moving a tile by a row makes it pass 4 others, so the pairs in the wrong order are always even
function issolvable(table)
  tiles = filter(!=(0), vec(permutedims(table)))
  return iseven(count(tiles[i] > tiles[j] for j = 2:(CELLS - 1) for i = 1:(j - 1)))
end

const DEFAULTHEURISTIC = Once(TileHeuristic)

start(puzzle::Puzzle24) = puzzle.board
goal(::Puzzle24) = GOAL
neighbours(::Puzzle24, board) = nextboards(board)
heuristic(::Puzzle24) = DEFAULTHEURISTIC()

# the tile that slides goes where the empty cell was
moves(::Puzzle24, path) = [tile(b, emptycell(a)) for (a, b) in zip(path, path[2:end])]

showstate(io::IO, ::Puzzle24, board) = printtable(io, unpack(board))

end # module
