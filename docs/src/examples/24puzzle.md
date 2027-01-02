# 24-Puzzle Example

The 24 puzzle is the 5×5 version of the [15 puzzle](15puzzle.md): 24 tiles and an empty cell, and the only move is to slide a tile into the empty cell. It is much harder, because there are about 8·10²⁴ boards that can be solved, against 10¹³ of the 15 puzzle, and the best solution of a random one has about 100 moves. This example shows how to make a strong heuristic with a [`PatternDatabase`](@ref).

![The solution of a board that needs 48 moves, with the tiles in their final place in blue](./24puzzle.gif)

!!! tip "Speed"
    `astar` expands about 590,000 boards per second: it solves one that needs 52 moves after 38,883 of them, in 0.07 s. `parallel_idastar` visits about 3 million boards per second with 4 threads. See [Speed](../speed.md) for the computer and the other puzzles.

This puzzle is in the [puzzles package](../puzzles.md), as `Puzzle24`. The complete code can be found in [`puzzle24.jl`](https://github.com/PaoloSarti/AStarSearch.jl/blob/main/lib/AStarSearchPuzzles/src/puzzle24.jl).

## State Representation

Each cell needs 5 bits, so the whole board fits in a `UInt128`:

```julia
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
```

## Moves

```julia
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
```

## Pattern Databases

The Manhattan distance looks at one tile at a time, as if the others weren't there. A pattern database looks instead at a group of tiles, and ignores the others: the patterns are few enough to compute the exact number of moves for all of them, once, with a search that starts from the goal.

The pattern contains the cells of the tiles of the group, and the region where the empty cell can go without moving them. Most of the times all the free cells are connected, but the tiles can also split them:

```julia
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
```

[`permutationindex`](@ref) gives a position in the table to each way to place the tiles, without unused entries.

Each database only counts the moves of the tiles of its group. If the groups have no tiles in common a move is never counted twice, so the costs can be added:

```julia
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
```

The estimate is optimistic and consistent, so `astar` finds the shortest solution. The two sums for the board and its mirror image use the same tables, so the second one doesn't need more memory.

### Why the Empty Cell Matters

It is simpler to ignore the empty cell too, but the heuristic is weaker: on 20000 random boards the average estimate goes from 77.7 to 80.6 moves, and `astar` expands 2 to 4 times fewer states on the boards of this page.

Korf and Felner, who introduced these additive databases (see the [References](../references.md#Pattern-databases)), also follow the empty cell while they fill the tables, but then they only keep the lowest cost among all its positions. Their tables are smaller, but that estimate can be inconsistent, and `astar` would need `reopen_closedset = true`.

## Solving the Puzzle

```julia
using AStarSearch, AStarSearchPuzzles

puzzle = Puzzle24([
  1 3 5 10 15
  6 8 4 0 9
  7 18 11 13 20
  17 2 21 14 19
  16 12 22 23 24
])

result = solve(puzzle)
result.cost # 48
moves(puzzle, result.path) # the tiles to slide
```

The first time `solve` makes the databases, that takes about 10 seconds with 4 threads, or 30 with one. Then all the puzzles use the same ones. To try other groups of tiles, make a `TileHeuristic` and pass it as the `heuristic`:

```julia
using AStarSearchPuzzles.TwentyFourPuzzle: TileHeuristic

groups = ((1, 2, 6, 7), (3, 4, 5, 10), (8, 9, 13, 14), (11, 12, 16, 17), (15, 19, 20, 24), (18, 21, 22, 23))
solve(puzzle; heuristic = TileHeuristic(groups))
```

These are the results of `astar` on ten boards for each number of random moves, with a timeout of 5 seconds for each board:

| Random moves | Solved, Manhattan distance | Solved, pattern databases | Time, Manhattan distance | Time, pattern databases |
|:------------ |:-------------------------- |:------------------------- |:------------------------ |:----------------------- |
| 60           | 8                          | 10                        | 19.7 s                   | 1.2 s                   |
| 80           | 1                          | 10                        | 46.6 s                   | 4.1 s                   |
| 100          | 0                          | 6                         | 50.3 s                   | 23.5 s                  |

A random board is still out of reach. In the paper by Felner, Korf and Hanan the ones solved with this kind of heuristic needed hundreds of billions of boards on average, that is days of search. A good solution is instead quick to find with [`anytime_astar`](@ref). On a board shuffled with 10000 moves, `Puzzle24(10_000)`:

```julia
result = solve(puzzle, anytime_astar; timeout = 10)
result.cost  # 130 moves, after 1 second it was 208
result.bound # 1.41: the best solution has at least 130 / 1.41 moves
```
