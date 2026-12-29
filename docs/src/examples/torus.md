# Torus Puzzle Example

The **Torus Puzzle** is a sliding-tile puzzle played on an N×M grid containing tiles 1…N·M.
Unlike the classic 15-puzzle there is **no empty cell** — every cell is occupied.
Rows and columns wrap around (cyclic shifts), so the grid behaves like the surface of a torus.

The complete, runnable code can be found in [`examples/torus.jl`](https://github.com/PaoloSarti/AStarSearch.jl/blob/main/examples/torus.jl).

## Problem Setup

### Goal State

Tile `t` belongs at row `⌈t/M⌉`, column `((t-1) mod M) + 1`.
For a 4×4 grid:

```
 1  2  3  4
 5  6  7  8
 9 10 11 12
13 14 15 16
```

### Valid Moves

There are `2N + 2M` moves from any state (16 for a 4×4 grid):

| Move              | Effect                        |
|:----------------- |:----------------------------- |
| Shift row i LEFT  | `[a, b, c, d] → [b, c, d, a]` |
| Shift row i RIGHT | `[a, b, c, d] → [d, a, b, c]` |
| Shift col j UP    | top element wraps to bottom   |
| Shift col j DOWN  | bottom element wraps to top   |

### State Representation

The whole grid is stored in a single integer, 4 bits for each cell of a 4×4 grid. There is
nothing to allocate for a new state, and comparing or hashing it is a single operation. A
`Matrix` for each state would be simpler, but several times slower.

Grids with up to 16 cells fit in a `UInt64`, and those with up to 25 in a `UInt128`.

```julia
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

const GOAL_STATE = pack(reshape(1:CELLS, COLS, ROWS)')
```

## Successor Generation

A shift only takes a few bit operations: select the row or the column with a mask, move all its
cells by one step, and bring the one that falls off to the opposite end.

```julia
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
```

## Heuristic Function

### Key Observation

Row shifts and column shifts address **independent dimensions**:

  - A **row shift** moves COLS tiles one step horizontally.
  - A **col shift** moves ROWS tiles one step vertically.

### Derivation

For each tile `t` at position `(r, c)` with goal position `(gr, gc)`:

```
dv(t) = min(|r - gr|, ROWS - |r - gr|)   # toroidal row distance
dh(t) = min(|c - gc|, COLS - |c - gc|)   # toroidal col distance
```

One row shift reduces the total horizontal distance by at most COLS, so:

```
h(s) = ⌈Σ dh(t) / COLS⌉  +  ⌈Σ dv(t) / ROWS⌉
```

This heuristic is **admissible** (never overestimates) and **consistent** (monotone), but it
looks at one tile at a time, as if each one could move without disturbing the others.

### Pattern Tables

A better estimate looks at **groups of 4 tiles**. For each group, a table contains the cheapest
way to bring its tiles to their goal cells, ignoring all the others, for every position they can
be in. There are only 16·15·14·13 = 43680 of them on a 4×4 grid, so a [`PatternDatabase`](@ref)
fills each table in a moment with a search that starts from the goal.

The costs of groups without tiles in common can be added, as long as a move is never counted
twice. A row shift moves COLS tiles, so each group only pays `1 / COLS` of the move for each of
its tiles that is shifted, and `1 / ROWS` in the same way for a column shift.

The tiles can be split by row, by column or in 2×2 blocks, and the heuristic is the highest of
these estimates. It is still admissible and consistent, but only for `GOAL_STATE`, because the
tables are made for that goal.

```julia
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
patternshifts(cells) =
  (map(cell -> shiftedcell(cell, shift...), cells) for shift in SHIFTS)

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
function heuristic(board::Board, goal::Board)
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
```

### How Much Does It Help?

Ten grids for each number of scrambling moves, with a timeout of 10 seconds for each grid. "Before"
is a `Matrix` for each state with the distances of the single tiles as heuristic, "after" is the
code of this page:

| Scrambling moves | Solved before | Solved after | Total time before | Total time after |
|:---------------- |:------------- |:------------ |:----------------- |:---------------- |
| 10               | 10            | 10           | 0.2 s             | 0.2 s            |
| 14               | 8             | 10           | 23 s              | 1.3 s            |
| 20               | 5             | 10           | 63 s              | 1.3 s            |
| 100              | 2             | 10           | 85 s              | 3.3 s            |

The best solutions of the grids scrambled with 100 moves only need 12 or 14 moves. Filling the
tables takes about 0.3 seconds plus the compilation, once, when the example is loaded.

## Solving the Puzzle

```julia
using AStarSearch

result = astar(nextstates, start, GOAL_STATE; heuristic = heuristic)

if result.status == :success
  println("Solved in $(length(result.path) - 1) moves!")
else
  println("No solution found: $(result.status)")
end
```

## Speedup via Weighted A\*

For larger grids, standard A\* may be slow.
With `weight` you can trade optimality for speed:

```julia
# usually much faster, solution at most 2× optimal
result = astar(nextstates, start, GOAL_STATE; heuristic = heuristic, weight = 2)

# the best solution found in 0.1 seconds
result = anytime_astar(nextstates, start, GOAL_STATE; heuristic = heuristic, timeout = 0.1)
```

With `cost = (_, _) -> 0` the search only follows the heuristic (greedy best-first search), but there is
no guarantee on the length of the solution, and it isn't always faster than a `weight`. These are the
results of the complete example on a grid scrambled with 20 moves:

| Search            | Moves of the solution | States explored |
|:----------------- |:--------------------- |:--------------- |
| `astar`           | 12                    | 2222            |
| `weight = 2`      | 12                    | 55              |
| `weight = 5`      | 22                    | 290             |
| Greedy, no costs  | 32                    | 2678            |

## Random Puzzle Generation

```julia
function random_torus(n_moves::Int; seed::Union{Int, Nothing} = nothing)
  seed !== nothing && Random.seed!(seed)
  board = GOAL_STATE
  all_ops = vcat(
    [(:row, i, d) for i = 1:ROWS for d in (-1, 1)],
    [(:col, j, d) for j = 1:COLS for d in (-1, 1)],
  )
  for _ = 1:n_moves
    (type, idx, dir) = rand(all_ops)
    if type == :row
      board = dir == 1 ? right(board, idx) : left(board, idx)
    else
      board = dir == 1 ? down(board, idx) : up(board, idx)
    end
  end
  return board
end

# 10-move scramble, reproducible
start = random_torus(10; seed = 42)
result = astar(nextstates, start, GOAL_STATE; heuristic = heuristic)
```
