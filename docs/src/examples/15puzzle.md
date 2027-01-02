# 15-Puzzle Example

The 15-puzzle is a classic sliding puzzle that consists of a 4×4 grid with 15 numbered tiles and one empty space. The goal is to rearrange the tiles from a given starting configuration to reach a specific goal state by sliding tiles into the empty space.

![The solution of a board, with the tiles in their final place in blue](./15puzzle.gif)

!!! tip "Speed"
    `astar` expands about 1.4 million boards per second: it solves one that needs 56 moves after 1,163,700 of them, in 0.8 s. `parallel_idastar` visits about 18 million boards per second with 4 threads. See [Speed](../speed.md) for the computer and the other puzzles.

This puzzle is in the [puzzles package](../puzzles.md), as `Puzzle15`. The complete code can be found in [`packedboard.jl`](https://github.com/PaoloSarti/AStarSearch.jl/blob/main/lib/AStarSearchPuzzles/src/packedboard.jl) and [`puzzle15.jl`](https://github.com/PaoloSarti/AStarSearch.jl/blob/main/lib/AStarSearchPuzzles/src/puzzle15.jl).

## Solving the Puzzle

```julia
using AStarSearch, AStarSearchPuzzles

puzzle = Puzzle15([
  1 2 3 4
  5 7 11 8
  9 6 0 12
  13 10 14 15
])
result = solve(puzzle)
result.cost
moves(puzzle, result.path) # the tiles to slide
```

`Puzzle15(200)` is instead a board shuffled with 200 random moves.

## State Representation

The simplest state is a struct with the 4×4 matrix of the tiles. It works, but it needs its own `==` and `hash`, otherwise two equal boards would count as different (see [Choosing the State](../problem.md#Choosing-the-State)), and each new board allocates a matrix.

A tile only needs 4 bits, so the whole board fits in a `UInt64`, and that number can be the state itself: it is stored inline, copied for free and fast to hash. To slide a tile, its 4 bits are moved to the place of the empty cell, whose bits are all 0.

Both representations expand the same states in the same order, but in our benchmarks (`benchmark/15puzzle.jl`) the packed one is about 4 times faster.

## Heuristic

The simplest good heuristic is the Manhattan distance: how many rows and columns each tile is away from its goal. When two neighbour tiles have to be swapped, one of them has to go around the other, so each of these pairs adds 2 moves.

More generally, when some tiles are already in their goal row or column but in the wrong order, some of them have to leave the line to let the others pass, and each one needs at least 2 more moves than its Manhattan distance. This is called linear conflict:

  - `3 2 1 4` in the first row has a Manhattan distance of 4, but two tiles have to move away and come back, so it needs at least 8 moves. Counting the swaps gives only 4
  - The tiles that can stay are the longest group already in the right order, all the others have to leave
  - Rows and columns can be added together, because leaving a row takes vertical moves and leaving a column takes horizontal ones

The 4 tiles of a line fit in 16 bits, so the cost of every possible line is computed once and stored in a table. Then the heuristic only has to add 8 numbers, 4 for the rows and 4 for the columns. It never overestimates and it is consistent, so `astar` finds the shortest solution.

`Puzzle15` uses the linear conflict. To try the simpler heuristic, that only counts the swaps:

```julia
using AStarSearchPuzzles: PackedBoard

solve(puzzle; heuristic = PackedBoard.heuristic)
```

On ten boards shuffled with 1000 random moves `astar` expands 5.5 times fewer states with the linear conflict than with the simpler heuristic, and it is about 7 times faster in total. The table also makes each evaluation cheaper.

## Harder Puzzles

The number of states to explore grows very quickly with the length of the solution. Boards shuffled with about 200 random moves are usually solved in less than a second, while after 1000 moves the best solution often has more than 50 moves, and finding it can take many seconds and gigabytes of memory. There are a few ways to deal with them:

```julia
puzzle = Puzzle15(1000)

# stop after 10 seconds, `result.status` is `:timeout` if the solution wasn't found
result = solve(puzzle; timeout = 10)

# give up on the shortest solution: a weighted heuristic finds a longer one much faster
result = solve(puzzle; weight = 2)

# the shortest solution found in 1 second: it has at most `result.bound` times the best moves
result = solve(puzzle, anytime_astar; timeout = 1)

# still find the shortest solution, keeping at most a million boards in memory
result = solve(puzzle, memory_bounded_astar)

# the same, more slowly but with very little memory
result = solve(puzzle, idastar)

# faster, if Julia was started with more threads
result = solve(puzzle, parallel_idastar)
```

[`idastar`](@ref) visits the same boards many times instead of keeping them in memory. These are the times and the peak memory of the whole Julia process (about 0.3 GB even for a small search) on three boards shuffled with 1000 random moves, with the simpler heuristic and with the linear conflict:

| Moves of the solution | `astar`, simpler     | `astar`, linear conflict  | `idastar`, simpler      | `idastar`, linear conflict  |
|:--------------------- |:-------------------- |:------------------------- |:----------------------- |:--------------------------- |
| 56                    | 5.5 s, 1.1 GB        | 1.1 s, 0.6 GB             | 10 s, 0.3 GB            | 1.2 s, 0.3 GB               |
| 54                    | 7.1 s, 1.3 GB        | 1.0 s, 0.6 GB             | 27 s, 0.3 GB            | 2.2 s, 0.3 GB               |
| 56                    | 27 s, 3.7 GB         | 1.0 s, 0.5 GB             | more than 100 s, 0.3 GB | 3.5 s, 0.3 GB               |

With a timeout of 10 seconds and the linear conflict both functions solved 10 of 10 of these shuffled boards, while with the simpler heuristic `astar` solved 5 and `idastar` 3 or 4, since one board takes about 10 seconds. A better heuristic often pays off more than a different algorithm. With more time, a bigger table (e.g. `tablesize = 2^20`, about 25 MB) saves a good part of the repeated visits of `idastar`.

[`memory_bounded_astar`](@ref) is usually the best choice for these boards. It keeps the first million of them, that is enough to avoid most of the repeated visits, and after that it is faster than `astar`, because looking at a board again takes less time than storing it. These are the total time on the ten boards and the peak memory of the process, with the linear conflict:

| Algorithm                                      | Time   | Peak memory | States expanded |
|:---------------------------------------------- |:------ |:----------- |:--------------- |
| `astar`                                        | 14.4 s | 1.0 GB      | 13.5 million    |
| `memory_bounded_astar`                         | 7.3 s  | 0.6 GB      | 13.9 million    |
| `memory_bounded_astar`, `maxstates = 100_000`  | 8.9 s  | 0.4 GB      | 22.6 million    |
| `idastar`                                      | 17.0 s | 0.4 GB      | 81.7 million    |

[`parallel_idastar`](@ref) uses more threads and as little memory as `idastar`. These are the total times on the same ten boards, on another machine with 4 cores:

| Algorithm                       | Time   | Peak memory | States expanded |
|:------------------------------- |:------ |:----------- |:--------------- |
| `idastar`                       | 14.5 s | 0.3 GB      | 81.7 million    |
| `parallel_idastar` on 2 threads | 9.5 s  | 0.3 GB      | 102 million     |
| `parallel_idastar` on 4 threads | 4.3 s  | 0.3 GB      | 78 million      |

[`parallel_astar`](@ref) uses more threads and more memory than `astar`. On the same boards and with the same 4 cores, but measured on another day:

| Algorithm                       | Time  | Peak memory | States expanded |
|:------------------------------- |:----- |:----------- |:--------------- |
| `astar`                         | 9.5 s | 0.9 GB      | 13.5 million    |
| `parallel_astar` on 2 threads   | 7.3 s | 1.2 GB      | 14.5 million    |
| `parallel_astar` on 4 threads   | 5.0 s | 1.6 GB      | 17.7 million    |
| `parallel_idastar` on 4 threads | 4.3 s | 0.3 GB      | 80 million      |

Here `parallel_idastar` is a better choice, because few paths lead to the same board and expanding one is very fast. `parallel_astar` is meant for the problems where that isn't true.

The number of expanded states of both changes with the threads. For `parallel_idastar` it is because the last iteration ends as soon as one of them finds the solution. The speedup on a single board can be much higher or lower for the same reason.

[`anytime_astar`](@ref) finds a solution of all these ten boards within 10 milliseconds, on average with 9 to 13% more moves than the shortest one. In a second it is already the shortest one for all of them, even if for some it isn't sure of it yet. `astar` solves 7 of them in a second. To be sure, `anytime_astar` needs about the same time as `astar`.

[`bidirectional_astar`](@ref) also starts from the solved board. It is useful when there isn't a good heuristic: on ten boards shuffled with 50 random moves and no heuristic at all it needs 0.1 seconds in total, while `astar` doesn't solve three of them in 3 seconds each. With the linear conflict it is instead about 3 times slower than `astar` on the hard boards above.
