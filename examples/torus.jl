using AStarSearch
using Random

# ---- Grid dimensions (change here for other sizes, up to 25 cells) ----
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

function showboard(board::Board)
  w = ndigits(CELLS) + 1
  for row in eachrow(unpack(board))
    println(join(lpad.(row, w)))
  end
  println()
  return nothing
end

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

# Index in the table for the cells where the tiles of a group are
patternindex(cells) = foldl((index, cell) -> index << BITS | Int(cell), cells; init = 0) + 1

# Search backwards from the goal, where each tile is in the cell with its same number.
# The cells are in a tuple, to not allocate a vector for each one of the positions.
function patterntable(tiles::Tuple)
  table = fill(typemax(UInt8), 1 << (BITS * length(tiles)))
  table[patternindex(tiles)] = 0
  queue = [tiles]
  for cells in queue # it grows during the loop
    cost = table[patternindex(cells)]
    for (isrow, line, step) in SHIFTS
      next = map(cell -> shiftedcell(cell, isrow, line, step), cells)
      moved = count(cells .!= next)
      nextcost = cost + moved * (MOVECOST ÷ (isrow ? COLS : ROWS))
      if nextcost < table[patternindex(next)]
        table[patternindex(next)] = nextcost
        push!(queue, next)
      end
    end
  end
  return table
end

# Different ways to split all the tiles in groups of 4: by row, by column and, if the sides are
# even, in 2x2 blocks starting from each of the 4 possible corners
function groupings()
  bygroup(tiles) = collect.(Iterators.partition(tiles, 4))
  cell(r, c) = mod(r, ROWS) * COLS + mod(c, COLS)
  res = [
    bygroup([cell(r, c) for r = 0:(ROWS - 1) for c = 0:(COLS - 1)]),
    bygroup([cell(r, c) for c = 0:(COLS - 1) for r = 0:(ROWS - 1)]),
  ]
  if iseven(ROWS) && iseven(COLS)
    for r0 = 0:1, c0 = 0:1
      blocks = [
        [cell(r, c), cell(r, c + 1), cell(r + 1, c), cell(r + 1, c + 1)] for
        r = r0:2:(ROWS - 1 + r0) for c = c0:2:(COLS - 1 + c0)
      ]
      push!(res, blocks)
    end
  end
  return res
end

const TABLES =
  [[(tiles, patterntable(Tuple(tiles))) for tiles in groups] for groups in groupings()]

# Sum the tables of the groups, and keep the best among the different ways to split the tiles.
# Admissible and consistent, but only for GOAL_STATE, that the tables are made for.
function heuristic(board::Board, goal::Board)
  # the opposite of the board: the cell of each tile
  cells = zero(Board)
  for cell = 0:(CELLS - 1)
    cells |= Board(cell) << (BITS * tile(board, cell))
  end
  best = 0
  for groups in TABLES
    total = 0
    for (tiles, table) in groups
      index = 0
      for t in tiles
        index = index << BITS | Int(tile(cells, t))
      end
      total += table[index + 1]
    end
    best = max(best, total)
  end
  return cld(best, MOVECOST)
end

# ---- Random puzzle generation ----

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

# ---- Move description (for solution printing) ----

function describe_move(s1::Board, s2::Board)
  for i = 1:ROWS
    left(s1, i) == s2 && return "Shift row $i LEFT"
    right(s1, i) == s2 && return "Shift row $i RIGHT"
  end
  for j = 1:COLS
    up(s1, j) == s2 && return "Shift col $j UP"
    down(s1, j) == s2 && return "Shift col $j DOWN"
  end
  return "(no change)"
end

# ---- Solver ----
#
# h_weight    (≥ 1.0): Weighted A* — inflates heuristic by this factor.
#             Guarantees solution cost ≤ h_weight × optimal.
#             h_weight = 1.0 → standard A* (optimal).
#
# cost_weight (≤ 1.0): Deflates per-step cost contribution.
#             At 0.0 → pure greedy best-first (no optimality guarantee).

function solve(
  start::Board;
  h_weight::Float64 = 1.0,
  cost_weight::Float64 = 1.0,
  timeout::Float64 = 30.0,
  verbose::Bool = true,
)
  h0 = heuristic(start, GOAL_STATE)
  if verbose
    mode = if h_weight == 1.0 && cost_weight == 1.0
      "standard A* (optimal)"
    elseif cost_weight == 0.0
      "greedy best-first (h only)"
    else
      "weighted: h×$(h_weight), g×$(cost_weight)"
    end
    println("[$mode]  h₀ = $h0")
    showboard(start)
  end

  weighted_heuristic = (s, g) -> h_weight * Float64(heuristic(s, g))
  weighted_cost = (_, _) -> cost_weight

  result = astar(
    nextstates,
    start,
    GOAL_STATE;
    heuristic = weighted_heuristic,
    cost = weighted_cost,
    timeout = timeout,
  )

  n_moves = length(result.path) - 1

  if result.status == :success
    if verbose
      println(
        "Solved in $n_moves move(s)  [scaled cost=$(round(result.cost, digits = 2))]  states explored: $(result.closedsetsize)\n",
      )
      for i = 2:length(result.path)
        move_desc = describe_move(result.path[i - 1], result.path[i])
        println("Move $(i-1): $move_desc")
        showboard(result.path[i])
      end
    end
  elseif result.status == :timeout
    verbose && println("Timeout after $(timeout)s — partial path: $n_moves moves")
  else
    verbose && println("No solution found: $(result.status)")
  end

  return result
end

if abspath(PROGRAM_FILE) == @__FILE__
  println("=" ^ 50)
  println("TEST 1: already at goal (expect 0 moves)")
  println("=" ^ 50)
  solve(GOAL_STATE)

  println("=" ^ 50)
  println("TEST 2: example from problem (row 1 shifted right ×2, expect 2 moves)")
  println("=" ^ 50)
  example = pack([
    3 4 1 2
    5 6 7 8
    9 10 11 12
    13 14 15 16
  ])
  solve(example)

  println("=" ^ 50)
  println("TEST 3: random puzzle scrambled with 10 moves (seed=42)")
  println("=" ^ 50)
  solve(random_torus(10; seed = 42))

  println("=" ^ 50)
  println("TEST 4: random puzzle scrambled with 15 moves (seed=7)")
  println("=" ^ 50)
  solve(random_torus(15; seed = 7))

  println()
  println("=" ^ 50)
  println("SPEEDUP COMPARISON — 20-move scramble (seed=99)")
  println("=" ^ 50)
  hard = random_torus(20; seed = 99)

  for (label, hw, cw) in [
    ("standard A* (optimal)", 1.0, 1.0),
    ("WA*  h×2   (≤2× optimal)", 2.0, 1.0),
    ("WA*  h×5   (≤5× optimal)", 5.0, 1.0),
    ("reduced cost ×0.5", 1.0, 0.5),
    ("greedy best-first (cost=0)", 1.0, 0.0),
  ]
    print(rpad(label, 38))
    r = solve(hard; h_weight = hw, cost_weight = cw, verbose = false)
    n = length(r.path) - 1
    println("  moves=$n  explored=$(r.closedsetsize)  status=$(r.status)")
  end
end
