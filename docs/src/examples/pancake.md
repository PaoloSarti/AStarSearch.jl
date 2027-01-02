# Pancake Sorting Example

A stack of pancakes, all with a different size, has to be sorted with the smallest one on top. The only move is to put a spatula somewhere in the stack and to flip all the pancakes above it.

![A stack of 9 pancakes, sorted with the fewest flips](./pancake.gif)

!!! tip "Speed"
    `astar` expands about 390,000 stacks per second: with 12 pancakes and the [least effort](@ref "Least Effort") it solved one after 1,024,064 of them, in 2.6 s. `parallel_idastar` visits about 8.6 million stacks per second with 4 threads. See [Speed](../speed.md) for the computer and the other puzzles.

It is a good problem to try [`weight`](@ref astar) and [`anytime_astar`](@ref), because it is easy to make it harder. This puzzle is in the [puzzles package](../puzzles.md), as `Pancakes`. The complete code can be found in [`pancake.jl`](https://github.com/PaoloSarti/AStarSearch.jl/blob/main/lib/AStarSearchPuzzles/src/pancake.jl).

## State Representation

The whole stack is stored in a single integer, 4 bits for each pancake, with the ones on top in the lowest bits. Pancakes are numbered from 1, the smallest:

```julia
const Stack = UInt64

pancake(stack::Stack, position) = (stack >> 4(position - 1)) % Int & 0xf

pack(sizes) = foldr((size, stack) -> stack << 4 | Stack(size), sizes; init = zero(Stack))

# How many pancakes there are: the bits after the last one are all 0
stacksize(stack::Stack) = cld(64 - leading_zeros(stack), 4)

sortedstack(n) = pack(1:n)
```

## Moves

```julia
# Reverse the first `count` pancakes
function flip(stack::Stack, count)
  flipped = zero(Stack)
  rest = stack
  for _ = 1:count
    flipped = flipped << 4 | (rest & 0xf)
    rest >>= 4
  end
  return rest << 4count | flipped
end

flips(stack::Stack) = [flip(stack, count) for count = 2:stacksize(stack)]
```

## Fewest Flips

There is a gap between two neighbours if their sizes aren't consecutive. The sorted stack has no gaps, and a flip only separates two neighbours, so each gap needs at least a flip:

```julia
# The last pancake has a gap below it if it isn't the biggest one
function hasgap(stack::Stack, position)
  n = stacksize(stack)
  below = position == n ? n + 1 : pancake(stack, position + 1)
  return abs(pancake(stack, position) - below) != 1
end

gaps(stack::Stack, goal::Stack) =
  count(position -> hasgap(stack, position), 1:stacksize(stack))
```

```julia
using AStarSearch, AStarSearchPuzzles

puzzle = Pancakes([3, 1, 5, 2, 4]) # from the top
moves(puzzle, solve(puzzle).path)  # how many pancakes to flip each time
```

This heuristic is so close to the real number of flips that the problem becomes easy: on ten random stacks of 15 pancakes `astar` never explored more than 541 states, out of more than a trillion.

## Least Effort

Now flipping more pancakes costs more. The states and the moves are the same, only the cost changes:

```julia
# How many pancakes were flipped to go from a stack to another: up to the last different one
flipsize(from::Stack, to::Stack) = stacksize(from ⊻ to)
```

There still has to be a flip for each gap, and all of them move at least 2 pancakes. One of them has to be as big as the pancakes above the deepest gap:

```julia
function effort(stack::Stack, goal::Stack)
  deepest = findlast(position -> hasgap(stack, position), 1:stacksize(stack))
  isnothing(deepest) && return 0
  return max(deepest, 2) + 2(gaps(stack, goal) - 1)
end
```

```julia
puzzle = Pancakes(12; effort = true) # a random stack
result = solve(puzzle)
```

This estimate is much further from the real cost, and the search much longer: on ten random stacks of 12 pancakes `astar` needs 27 seconds in total.

## When There Isn't Enough Time

If the best path isn't necessary, a `weight` greater than 1 makes the search faster. The cost is at most `weight` times the best one:

```julia
result = solve(puzzle; weight = 2)
```

[`anytime_astar`](@ref) doesn't need to choose between a fast search and a good path: it finds a first path, and it improves it until the time is over.

```julia
result = solve(puzzle, anytime_astar; timeout = 0.1)

result.status # :success, a path was found
result.cost
result.bound  # the cost is at most this number of times the best one
```

These are the results on the same ten stacks of 12 pancakes:

| Search                            | Solved | Average cost, compared to the best | Total time  |
|:--------------------------------- |:------ |:---------------------------------- |:----------- |
| `astar`                           | 10     | 1                                  | 27 s        |
| `astar`, `weight = 1.5`           | 10     | 1.004                              | 1.0 s       |
| `astar`, `weight = 2`             | 10     | 1.017                              | 0.025 s     |
| `astar`, `weight = 3`             | 10     | 1.071                              | 0.0005 s    |
| `astar`, `timeout = 0.1`          | 1      |                                    |             |
| `anytime_astar`, `timeout = 0.01` | 10     | 1.063                              | up to 0.1 s |
| `anytime_astar`, `timeout = 0.1`  | 10     | 1.026                              | up to 1 s   |
| `anytime_astar`, `timeout = 1`    | 10     | 1.003                              | up to 10 s  |
| `anytime_astar`                   | 10     | 1                                  | 18 s        |
