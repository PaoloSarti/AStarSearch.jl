# 15-Puzzle Example

The 15-puzzle is a classic sliding puzzle that consists of a 4×4 grid with 15 numbered tiles and one empty space. The goal is to rearrange the tiles from a given starting configuration to reach a specific goal state by sliding tiles into the empty space.

![The solution of a board, with the tiles in their final place in blue](./15puzzle.gif)

!!! tip "Speed"
    `astar` expands about 1.4 million boards per second: it solves one that needs 56 moves after 1,163,700 of them, in 0.8 s. `parallel_idastar` visits about 18 million boards per second with 4 threads. See [Speed](../speed.md) for the computer and the other puzzles.

## Problem Setup

First, we define the state structure and some helper functions:

```julia
struct State
  table::Array{Int8, 2}
end

# Define movement directions
UP = CartesianIndex(-1, 0)
DOWN = CartesianIndex(1, 0)
LEFT = CartesianIndex(0, -1)
RIGHT = CartesianIndex(0, 1)
DIRECTIONS = [UP, DOWN, LEFT, RIGHT]

# Goal state configuration
GOALSTATE = State([
  1 2 3 4
  5 6 7 8
  9 10 11 12
  13 14 15 0
])
FINALSTATEINDEXES = [findfirst(x -> x == i, GOALSTATE.table) for i = 1:15]
```

## State Manipulation

We need functions to find valid moves and generate next states:

```julia
# Find empty tile position
emptyposition(s::State) = findfirst(x -> x == 0, s.table)

# Check if a position is valid on the board
isvalidindex(c) = (0 < c[1] < 5) && (0 < c[2] < 5)

# Get available moves from current empty position
availablemoves(e::CartesianIndex) =
  [direction for direction in DIRECTIONS if isvalidindex(e + direction)]
availablemoves(s::State) = s |> emptyposition |> availablemoves

function move(s::State, direction::CartesianIndex)
  next = copy(s.table)
  cur = emptyposition(s)
  emptydest = cur + direction
  next[cur], next[emptydest] = next[emptydest], next[cur]
  return State(next)
end

function move!(s::State, direction::CartesianIndex)
  cur = emptyposition(s)
  emptydest = cur + direction
  s.table[cur], s.table[emptydest] = s.table[emptydest], s.table[cur]
  return nothing
end

function randominitialstate(n)
  s = copy(GOALSTATE)
  for _ = 1:n
    curavailablemoves = availablemoves(s)
    selectedmove = rand(curavailablemoves)
    move!(s, selectedmove)
  end
  return s
end

# Generate next states by applying available moves
nextstates(s::State) = map(x -> move(s, x), availablemoves(s))
```

## Performance and correctness Considerations

The search recognizes the states that it has already visited with `==` and `hash`, like a `Dict`. A struct that contains an array needs both of them, otherwise two equal boards would count as different. The whole board fits in a 64-bit integer, that is fast to hash:

```julia
Base.copy(s::State) = State(copy(s.table))
Base.:(==)(s1::State, s2::State) = s1.table == s2.table

function Base.hash(s::State, h::UInt)
  # the whole board fits in 64 bits, 4 for each cell
  board = UInt64(0)
  for tile in s.table
    board = board << 4 | UInt64(tile)
  end
  return hash(board, h)
end
```

The search uses them by itself, without passing a `key`. See [Choosing the State](../problem.md#Choosing-the-State) for what happens without them.

## Heuristic Function

For efficient pathfinding, we use a combination of Manhattan distance and swap count:

```julia
manhattan(c1::CartesianIndex, c2::CartesianIndex) = c1 - c2 |> x -> x.I .|> abs |> sum

function countswaps(s::State)
  acc = 0
  for j = 1:3, i = 1:3
    # horizontal swap
    if (s.table[i, j] == GOALSTATE.table[i + 1, j]) &&
       (s.table[i + 1, j] == GOALSTATE.table[i, j])
      acc += 1
    end
    #vertical swap
    if (s.table[i, j] == GOALSTATE.table[i, j + 1]) &&
       (s.table[i, j + 1] == GOALSTATE.table[i, j])
      acc += 1
    end
  end
  return acc
end

function heuristicmanhattanandswaps(s::State)
  # Manhattan distance component
  manhattan_sum =
    sum(manhattan(findfirst(x -> x == i, s.table), FINALSTATEINDEXES[i]) for i = 1:15)

  # Swap count component
  swaps = countswaps(s)

  return manhattan_sum + 2*swaps
end

# For A* search interface
heuristic(s, goal) = heuristicmanhattanandswaps(s)
```

## Solving the Puzzle

Now we can solve the puzzle using A* search:

```julia
using AStarSearch

# Example starting state
start = State([
  1 2 3 4
  5 7 11 8
  9 6 0 12
  13 10 14 15
])

function solve_15_puzzle(start::State, heuristic = heuristic; kwargs...)
  return astar(nextstates, start, GOALSTATE; heuristic = heuristic, kwargs...)
end

# Find solution path
result = solve_15_puzzle(start)

function print_result(result)
  if result.status == :success
    println("Solution found in $(result.cost) moves!")
    # Path contains the sequence of states from start to goal
    for state in result.path
      display(state.table)
      println()
    end
  else
    println("No solution found.")
  end
end

print_result(result)
```

## A Faster State Representation

The hash function above already packs the whole board in 64 bits. The next step is to use that number as the state itself: a `UInt64` can be stored inline and copied for free, while each `State` allocates a matrix.

```julia
# cells are numbered by row from 0 to 15
tile(board::UInt64, cell) = (board >> 4cell) % Int & 0xf

pack(table) =
  sum(UInt64(table[row + 1, col + 1]) << 4(4row + col) for row = 0:3 for col = 0:3)

function emptycell(board::UInt64)
  cell = 0
  while tile(board, cell) != 0
    cell += 1
  end
  return cell
end

function neighbours(board::UInt64)
  empty = emptycell(board)
  row, col = divrem(empty, 4)
  # the tile in `cell` goes to the empty cell, whose bits are all 0
  function move(cell)
    moved = UInt64(tile(board, cell))
    return board - (moved << 4cell) + (moved << 4empty)
  end
  states = UInt64[]
  sizehint!(states, 4)
  row > 0 && push!(states, move(empty - 4))
  row < 3 && push!(states, move(empty + 4))
  col > 0 && push!(states, move(empty - 1))
  col < 3 && push!(states, move(empty + 1))
  return states
end

# Manhattan distance, plus 2 for each pair of neighbour tiles that have to be swapped
function heuristic(board::UInt64, goal)
  distance = 0
  for cell = 0:15
    t = tile(board, cell)
    t == 0 && continue
    row, col = divrem(cell, 4)
    goalrow, goalcol = divrem(t - 1, 4)
    distance += abs(row - goalrow) + abs(col - goalcol)
    if row < 3 && col < 3
      if t == cell + 5 && tile(board, cell + 4) == cell + 1
        distance += 2
      end
      if t == cell + 2 && tile(board, cell + 1) == cell + 1
        distance += 2
      end
    end
  end
  return distance
end
```

The search doesn't change, only the types and functions passed to `astar`:

```julia
goal = pack(GOALSTATE.table)
result = astar(neighbours, pack(start.table), goal; heuristic = heuristic)
```

Both representations expand the same states in the same order, but in our benchmarks (`benchmark/15puzzle.jl`) this one is about 4 times faster.

## A Stronger Heuristic

The heuristic above only notices neighbour tiles that have to be swapped. More generally, when some tiles are already in their goal row or column but in the wrong order, some of them have to leave the line to let the others pass, and each one needs at least 2 more moves than its Manhattan distance. This is called linear conflict:

  - `3 2 1 4` in the first row has a Manhattan distance of 4, but two tiles have to move away and come back, so it needs at least 8 moves. Counting the swaps gives only 4
  - The tiles that can stay are the longest group already in the right order, all the others have to leave
  - Rows and columns can be added together, because leaving a row takes vertical moves and leaving a column takes horizontal ones

The 4 tiles of a line fit in 16 bits, so the cost of every possible line can be computed once and stored in a table. Then the heuristic only has to add 8 numbers, 4 for the rows and 4 for the columns:

```julia
# Moves needed along a row or a column with these 4 tiles: the distance of each tile from its
# goal position in that direction, plus 2 for each tile that has to leave the line to let the
# others pass. `goalof(tile)` returns the goal line of a tile and its goal position in that line.
function linecost(goalof, line, tiles)
  distance = 0
  goals = Int[] # goal positions of the tiles that are already in their goal line
  ordered = Int[] # for each one of them, how many can stay up to there, itself included
  for (i, t) in enumerate(tiles)
    t == 0 && continue
    goalline, goal = goalof(t)
    distance += abs(i - 1 - goal)
    if goalline == line
      stay = maximum(ordered[goals .< goal]; init = 0) + 1
      push!(goals, goal)
      push!(ordered, stay)
    end
  end
  return distance + 2(length(goals) - maximum(ordered; init = 0))
end

# A line has only 2^16 possible values: compute all the costs once
linecosts(goalof) = [
  UInt8(linecost(goalof, line, [(tiles >> 4i) & 0xf for i = 0:3])) for
  tiles = 0:0xffff, line = 0:3
]

rowgoal(tile) = divrem(tile - 1, 4)
columngoal(tile) = reverse(rowgoal(tile))

const ROWCOSTS = linecosts(rowgoal)
const COLUMNCOSTS = linecosts(columngoal)

rowtiles(board::UInt64, row) = (board >> 16row) % Int & 0xffff

function columntiles(board::UInt64, col)
  tiles = (board >> 4col) & 0x000f000f000f000f
  tiles |= tiles >> 12
  return (tiles & 0xff | (tiles >> 24) & 0xff00) % Int
end

# Manhattan distance, plus 2 for each tile that has to leave its goal row or column to let
# others pass (linear conflict)
function linearconflict(board::UInt64, goal)
  distance = 0
  for line = 0:3
    distance += ROWCOSTS[rowtiles(board, line) + 1, line + 1]
    distance += COLUMNCOSTS[columntiles(board, line) + 1, line + 1]
  end
  return distance
end
```

It never overestimates and it is consistent, so `astar` still finds the shortest solution:

```julia
result = astar(neighbours, pack(start.table), goal; heuristic = linearconflict)
```

On ten boards shuffled with 1000 random moves `astar` expands 5.5 times fewer states than with the heuristic above, and it is about 7 times faster in total. The table also makes each evaluation cheaper.

This version is in the [puzzles package](../puzzles.md), as `Puzzle15`. The complete code can be found in [`packedboard.jl`](https://github.com/PaoloSarti/AStarSearch.jl/blob/main/lib/AStarSearchPuzzles/src/packedboard.jl) and [`puzzle15.jl`](https://github.com/PaoloSarti/AStarSearch.jl/blob/main/lib/AStarSearchPuzzles/src/puzzle15.jl):

```julia
using AStarSearchPuzzles

puzzle = Puzzle15([
  1 2 3 4
  5 7 11 8
  9 6 0 12
  13 10 14 15
])
moves(puzzle, solve(puzzle).path) # the tiles to slide
```

## Harder Puzzles

The number of states to explore grows very quickly with the length of the solution. Boards shuffled with about 200 random moves are usually solved in less than a second, while after 1000 moves the best solution often has more than 50 moves, and finding it can take many seconds and gigabytes of memory. There are a few ways to deal with them:

```julia
# stop after 10 seconds, `result.status` is `:timeout` if the solution wasn't found
result = astar(neighbours, board, goal; heuristic = linearconflict, timeout = 10)

# give up on the shortest solution: a weighted heuristic finds a longer one much faster
result = astar(neighbours, board, goal; heuristic = linearconflict, weight = 2)

# the shortest solution found in 1 second: it has at most `result.bound` times the best moves
result = anytime_astar(neighbours, board, goal; heuristic = linearconflict, timeout = 1)

# still find the shortest solution, keeping at most a million boards in memory
result = memory_bounded_astar(neighbours, board, goal; heuristic = linearconflict)

# the same, more slowly but with very little memory
result = idastar(neighbours, board, goal; heuristic = linearconflict)

# faster, if Julia was started with more threads
result = parallel_idastar(neighbours, board, goal; heuristic = linearconflict)
```

[`idastar`](@ref) visits the same boards many times instead of keeping them in memory. These are the times and the peak memory of the whole Julia process (about 0.3 GB even for a small search) on three boards shuffled with 1000 random moves, with both heuristics:

| Moves of the solution | `astar`, `heuristic` | `astar`, `linearconflict` | `idastar`, `heuristic`  | `idastar`, `linearconflict` |
|:--------------------- |:-------------------- |:------------------------- |:----------------------- |:--------------------------- |
| 56                    | 5.5 s, 1.1 GB        | 1.1 s, 0.6 GB             | 10 s, 0.3 GB            | 1.2 s, 0.3 GB               |
| 54                    | 7.1 s, 1.3 GB        | 1.0 s, 0.6 GB             | 27 s, 0.3 GB            | 2.2 s, 0.3 GB               |
| 56                    | 27 s, 3.7 GB         | 1.0 s, 0.5 GB             | more than 100 s, 0.3 GB | 3.5 s, 0.3 GB               |

With a timeout of 10 seconds and `linearconflict` both functions solved 10 of 10 of these shuffled boards, while with the simpler heuristic `astar` solved 5 and `idastar` 3 or 4, since one board takes about 10 seconds. A better heuristic often pays off more than a different algorithm. With more time, a bigger table (e.g. `tablesize = 2^20`, about 25 MB) saves a good part of the repeated visits of `idastar`.

[`memory_bounded_astar`](@ref) is usually the best choice for these boards. It keeps the first million of them, that is enough to avoid most of the repeated visits, and after that it is faster than `astar`, because looking at a board again takes less time than storing it. These are the total time on the ten boards and the peak memory of the process, with `linearconflict`:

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

[`bidirectional_astar`](@ref) also starts from the solved board. It is useful when there isn't a good heuristic: on ten boards shuffled with 50 random moves and no heuristic at all it needs 0.1 seconds in total, while `astar` doesn't solve three of them in 3 seconds each. With `linearconflict` it is instead about 3 times slower than `astar` on the hard boards above.

This example demonstrates how AStarSearch.jl can be used to solve complex puzzles while maintaining good performance through careful state representation and heuristic design.
