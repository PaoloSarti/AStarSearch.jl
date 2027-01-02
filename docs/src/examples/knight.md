# Knight Moves Example

How many moves does a knight need to go from a square to another one, on an infinite chessboard? This is the problem of the [Quick Start](../index.md#Quick-Start). It is in the [puzzles package](../puzzles.md), as `Knight`. The complete code can be found in [`knight.jl`](https://github.com/PaoloSarti/AStarSearch.jl/blob/main/lib/AStarSearchPuzzles/src/knight.jl).

![The knight goes from (0, 0) to (20, 13) in 11 moves](./knight.gif)

!!! tip "Speed"
    `astar` expands about 1.6 million squares per second: without a heuristic it gets to `(1000, 650)` after 4,226,296 of them, in 2.6 s. With the heuristic of this page 550 are enough. See [Speed](../speed.md) for the computer and the other puzzles.

## State and Moves

The state is the square of the knight, a pair of integers. There is no chessboard in memory: the squares are generated when the search reaches them, so it doesn't matter that they are infinite.

```julia
const MOVES = [(1, 2), (2, 1), (2, -1), (1, -2), (-1, -2), (-2, -1), (-2, 1), (-1, 2)]

knightmoves((x, y)) = [(x + dx, y + dy) for (dx, dy) in MOVES]
```

## Heuristic

Each move covers at most 2 squares in a direction, and 3 in total. The remaining moves are at least the distance divided by these numbers, rounded up:

```julia
function knightheuristic((x, y), (goalx, goaly))
  dx, dy = abs(goalx - x), abs(goaly - y)
  return max(cld(dx, 2), cld(dy, 2), cld(dx + dy, 3))
end
```

## Solving the Puzzle

```julia
using AStarSearch, AStarSearchPuzzles

puzzle = Knight((0, 0), (20, 13))
result = solve(puzzle)
result.cost # 11
moves(puzzle, result.path) # [(1, 2), (1, 2), (2, 1), ...]
```

`showstate` draws the part of the chessboard with the start, the goal and the knight:

```julia
showstate(Knight((0, 0), (5, 3)), (2, 1))
# .....X
# ......
# ..@...
# ......
```

## What the Heuristic Changes

Without a heuristic the search grows in all the directions. With this one it goes almost straight to the goal:

```julia
solve(puzzle; heuristic = defaultheuristic)
solve(puzzle, bidirectional_astar; heuristic = defaultheuristic)
```

| Goal          | Moves | `astar` | `astar`, no heuristic | `bidirectional_astar`, no heuristic |
|:------------- |:----- |:------- |:--------------------- |:----------------------------------- |
| `(20, 13)`    | 11    | 11      | 1,548                 | 647                                 |
| `(200, 130)`  | 110   | 110     | 167,887               | 81,011                              |
| `(1000, 650)` | 550   | 550     | 4,226,296             | 2,098,851                           |

These are the expanded states. To the farthest goal `astar` takes less than a millisecond with the heuristic, and about 3 seconds without it. The [bidirectional search](@ref bidirectional_astar) halves the states, because two small areas are smaller than a large one, but here a good heuristic is worth much more.
