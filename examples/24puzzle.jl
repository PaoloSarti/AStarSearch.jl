# 24 puzzle
#
# The 5x5 version of the 15 puzzle: 24 tiles and an empty cell, and the only move is to slide a
# tile into the empty cell. There are about 8 * 10^24 boards that can be solved, and a random one
# needs about 100 moves, so it takes a strong heuristic: the pattern databases.

using Random
using AStarSearch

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

# The cells next to each one
const ADJACENT = map(0:(CELLS - 1)) do cell
  row, col = divrem(cell, SIDE)
  adjacent = Int[]
  row > 0 && push!(adjacent, cell - SIDE)
  row < SIDE - 1 && push!(adjacent, cell + SIDE)
  col > 0 && push!(adjacent, cell - 1)
  col < SIDE - 1 && push!(adjacent, cell + 1)
  return adjacent
end

function emptycell(board::Board)
  cell = 0
  while tile(board, cell) != 0
    cell += 1
  end
  return cell
end

function neighbours(board::Board)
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

"""
The sum of the databases of some groups, that must have all the tiles exactly once. The same
databases also estimate the mirrored board, and the result is the highest of the two sums.
"""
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

# ---- Random boards ----

# Random moves from the goal, without undoing the last one
function random_board(moves; seed = nothing)
  rng = isnothing(seed) ? Random.default_rng() : MersenneTwister(seed)
  previous = board = GOAL
  for _ = 1:moves
    next = rand(rng, filter(!=(previous), neighbours(board)))
    previous, board = board, next
  end
  return board
end

function showboard(board::Board)
  for row in eachrow(unpack(board))
    println(join(lpad.(replace(row, 0 => "."), 3)))
  end
  println()
  return nothing
end

# ---- Solver ----

function solve(board::Board, heuristic; search = astar, timeout = 30)
  time = @elapsed result = search(neighbours, board, GOAL; heuristic, timeout)
  println(
    "$search: $(result.status), $(result.cost) moves, ",
    "$(result.closedsetsize) boards explored in $(round(time, digits = 2)) s",
  )
  return result
end

# julia --threads=auto 24puzzle.jl
if abspath(PROGRAM_FILE) == @__FILE__
  println("Making the pattern databases")
  @time heuristic = TileHeuristic()

  for (moves, seed) in ((60, 1), (80, 1), (100, 3))
    start = random_board(moves; seed)
    println("\nShuffled with $moves moves, at least $(heuristic(start)) needed")
    showboard(start)
    for search in (astar, memory_bounded_astar)
      solve(start, heuristic; search)
    end
  end

  # the best path is too hard to find, but not a good one
  println("\nShuffled with 10000 moves")
  board = random_board(10_000; seed = 1)
  showboard(board)
  for timeout in (1, 10)
    result = anytime_astar(neighbours, board, GOAL; heuristic, timeout)
    bound = round(result.bound, digits = 2)
    println("after $timeout s: $(result.cost) moves, at most $bound times the best")
  end
end
