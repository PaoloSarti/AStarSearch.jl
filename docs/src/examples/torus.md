# Torus Puzzle Example

The **Torus Puzzle** is a sliding-tile puzzle played on an N×M grid containing tiles 1…N·M.
Unlike the classic 15-puzzle there is **no empty cell** — every cell is occupied.
Rows and columns wrap around (cyclic shifts), so the grid behaves like the surface of a torus.

![The solution of a grid, with the tiles in their final place in blue](./torus.gif)

!!! tip "Speed"
    `astar` expands about 260,000 grids per second: it solves one shuffled with 100 moves after 58,556 of them, in 0.23 s. `parallel_idastar` visits about 2.2 million grids per second with 4 threads. See [Speed](../speed.md) for the computer and the other puzzles.

This puzzle is in the [puzzles package](../puzzles.md), as `Torus`. The complete code can be found in [`torus.jl`](https://github.com/PaoloSarti/AStarSearch.jl/blob/main/lib/AStarSearchPuzzles/src/torus.jl).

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

A 4×4 grid fits in a `UInt64`. A shift only takes a few bit operations: select the row or the
column with a mask, move all its cells by one step, and bring the one that falls off to the
opposite end.

## Heuristic Function

### Key Observation

Row shifts and column shifts address **independent dimensions**:

  - A **row shift** moves M tiles one step horizontally.
  - A **col shift** moves N tiles one step vertically.

### Derivation

For each tile `t` at position `(r, c)` with goal position `(gr, gc)`:

```
dv(t) = min(|r - gr|, N - |r - gr|)   # toroidal row distance
dh(t) = min(|c - gc|, M - |c - gc|)   # toroidal col distance
```

One row shift reduces the total horizontal distance by at most M, so:

```
h(s) = ⌈Σ dh(t) / M⌉  +  ⌈Σ dv(t) / N⌉
```

This heuristic is **admissible** (never overestimates) and **consistent** (monotone), but it
looks at one tile at a time, as if each one could move without disturbing the others.

### Pattern Tables

A better estimate looks at **groups of 4 tiles**. For each group, a table contains the cheapest
way to bring its tiles to their goal cells, ignoring all the others, for every position they can
be in. There are only 16·15·14·13 = 43680 of them on a 4×4 grid, so a [`PatternDatabase`](@ref)
fills each table in a moment with a search that starts from the goal.

The costs of groups without tiles in common can be added, as long as a move is never counted
twice. A row shift moves M tiles, so each group only pays `1 / M` of the move for each of
its tiles that is shifted, and `1 / N` in the same way for a column shift.

The tiles can be split by row, by column or in 2×2 blocks, and the heuristic is the highest of
these estimates. It is still admissible and consistent, but only for the goal above,
because the tables are made for it.

### How Much Does It Help?

Ten grids for each number of scrambling moves, with a timeout of 10 seconds for each grid. "Before"
is a `Matrix` for each state with the distances of the single tiles as heuristic, "after" is the
`Torus` of the package:

| Scrambling moves | Solved before | Solved after | Total time before | Total time after |
|:---------------- |:------------- |:------------ |:----------------- |:---------------- |
| 10               | 10            | 10           | 0.2 s             | 0.2 s            |
| 14               | 8             | 10           | 23 s              | 1.3 s            |
| 20               | 5             | 10           | 63 s              | 1.3 s            |
| 100              | 2             | 10           | 85 s              | 3.3 s            |

The best solutions of the grids scrambled with 100 moves only need 12 or 14 moves. Filling the
tables takes about 0.3 seconds plus the compilation, once, when the package is installed.

## Solving the Puzzle

```julia
using AStarSearch, AStarSearchPuzzles

puzzle = Torus([
  3 4 1 2
  5 6 7 8
  9 10 11 12
  13 14 15 16
])

result = solve(puzzle)
result.cost # 2
moves(puzzle, result.path) # ["row 1 left", "row 1 left"]
```

`Torus(20)` is instead a grid shuffled with 20 random moves.

## Speedup via Weighted A\*

For larger grids, standard A\* may be slow.
With `weight` you can trade optimality for speed:

```julia
# usually much faster, solution at most 2× optimal
result = solve(puzzle; weight = 2)

# the best solution found in 0.1 seconds
result = solve(puzzle, anytime_astar; timeout = 0.1)
```

With `cost = (_, _) -> 0` the search only follows the heuristic (greedy best-first search), but there is
no guarantee on the length of the solution, and it isn't always faster than a `weight`. These are the
results on a grid scrambled with 20 moves:

| Search            | Moves of the solution | States explored |
|:----------------- |:--------------------- |:--------------- |
| `astar`           | 12                    | 2222            |
| `weight = 2`      | 12                    | 55              |
| `weight = 5`      | 22                    | 290             |
| Greedy, no costs  | 32                    | 2678            |
