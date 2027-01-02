# 24-Puzzle Example

The 24 puzzle is the 5×5 version of the [15 puzzle](15puzzle.md): 24 tiles and an empty cell, and the only move is to slide a tile into the empty cell. It is much harder, because there are about 8·10²⁴ boards that can be solved, against 10¹³ of the 15 puzzle, and the best solution of a random one has about 100 moves. This example shows how to make a strong heuristic with a [`PatternDatabase`](@ref).

![The solution of a board that needs 48 moves, with the tiles in their final place in blue](./24puzzle.gif)

!!! tip "Speed"
    `astar` expands about 590,000 boards per second: it solves one that needs 52 moves after 38,883 of them, in 0.07 s. `parallel_idastar` visits about 3 million boards per second with 4 threads. See [Speed](../speed.md) for the computer and the other puzzles.

This puzzle is in the [puzzles package](../puzzles.md), as `Puzzle24`. The complete code can be found in [`puzzle24.jl`](https://github.com/PaoloSarti/AStarSearch.jl/blob/main/lib/AStarSearchPuzzles/src/puzzle24.jl).

## State Representation

Each cell needs 5 bits, so the whole board fits in a `UInt128`. The rest is the same as in the 15 puzzle: a move only moves the 5 bits of a tile to the empty cell.

## Pattern Databases

The Manhattan distance looks at one tile at a time, as if the others weren't there. A pattern database looks instead at a group of tiles, and ignores the others: the patterns are few enough to compute the exact number of moves for all of them, once, with a search that starts from the goal.

The pattern contains the cells of the tiles of the group, and the region where the empty cell can go without moving them. Most of the times all the free cells are connected, but the tiles can also split them. [`permutationindex`](@ref) gives a position in the table to each way to place the tiles, without unused entries.

Each database only counts the moves of the tiles of its group. If the groups have no tiles in common a move is never counted twice, so the costs can be added. The more tiles are in a group the better is the estimate, but there are about 20 times more patterns for each tile added. The default is four groups of 5 tiles and one of 4, that take about 100 MB.

Swapping the rows and the columns of a board gives another one that needs the same moves. So the same databases also estimate the mirrored board, without more memory, and the heuristic is the highest of the two sums. It is optimistic and consistent, so `astar` finds the shortest solution.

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
