# 15-Puzzle Example

The 15-puzzle is a classic sliding puzzle that consists of a 4×4 grid with 15 numbered tiles and one empty space. The goal is to rearrange the tiles from a given starting configuration to reach a specific goal state by sliding tiles into the empty space.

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

For efficient state comparison and storage in the closed set, we provide a custom hash function that compresses the entire board state into a single 64-bit integer:

```julia
Base.copy(s::State) = State(copy(s.table))
Base.:(==)(s1::State, s2::State) = s1.table == s2.table

function Base.hash(s::State)
  h = UInt64(0)
  for j = 1:4, i = 1:4
    h += s.table[i, j]
    h <<= 4
  end
  return h
end
```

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

The custom hash function above already packs the whole board in 64 bits. The next step is to use that number as the state itself: a `UInt64` can be stored inline and copied for free, while each `State` allocates a matrix.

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

Both representations expand the same states in the same order, but in our benchmarks (`benchmark/15puzzle.jl`) this one is about 3 times faster.

## Harder Puzzles

The number of states to explore grows very quickly with the length of the solution. Boards shuffled with about 200 random moves are usually solved in less than a second, while after 1000 moves the best solution often has more than 50 moves, and finding it can take many seconds and gigabytes of memory. There are a few ways to deal with them:

```julia
# stop after 10 seconds, `result.status` is `:timeout` if the solution wasn't found
result = astar(neighbours, board, goal; heuristic = heuristic, timeout = 10)

# give up on the shortest solution: an inflated heuristic finds a longer one much faster
inflated(board, goal) = 2heuristic(board, goal)
result = astar(neighbours, board, goal; heuristic = inflated)

# still find the shortest solution, more slowly but with very little memory
result = idastar(neighbours, board, goal; heuristic = heuristic)
```

[`idastar`](@ref) visits the same boards many times instead of keeping them in memory. These are the times and the peak memory of the whole Julia process (about 0.3 GB even for a small search) on boards shuffled with 1000 random moves:

| Moves of the solution | `astar`        | `idastar`      |
|:--------------------- |:-------------- |:-------------- |
| 56                    | 4.1 s, 1.3 GB  | 7.4 s, 0.3 GB  |
| 54                    | 5.2 s, 1.4 GB  | 18 s, 0.3 GB   |
| 56                    | 20 s, 4.0 GB   | 81 s, 0.3 GB   |

So `astar` is the best choice as long as its states fit in memory: with a timeout of 10 seconds it solved 7 of 10 of these boards, `idastar` 3. With more time, a bigger table (e.g. `tablesize = 2^20`, about 25 MB) saves a good part of the repeated visits.

This example demonstrates how AStarSearch.jl can be used to solve complex puzzles while maintaining good performance through careful state representation and heuristic design.
