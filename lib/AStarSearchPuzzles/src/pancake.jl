# Pancake sorting
#
# A stack of pancakes, all with a different size, has to be sorted with the smallest one on top.
# The only move is to put a spatula somewhere in the stack, and to flip all the pancakes above it.
#
# There are two versions: the fewest flips, and the least effort, where flipping more pancakes
# costs more.

module PancakePuzzle

using Random
import ..AStarSearchPuzzles: Puzzle
import ..AStarSearchPuzzles: goal, heuristic, moves, neighbours, options, showstate, start

# ---- State representation ----

# The whole stack in a single integer, 4 bits for each pancake: the ones on top are in the lowest
# bits. Pancakes are numbered from 1, the smallest, and a stack can have up to 15 of them
const Stack = UInt64

pancake(stack::Stack, position) = (stack >> 4(position - 1)) % Int & 0xf

pack(sizes) = foldr((size, stack) -> stack << 4 | Stack(size), sizes; init = zero(Stack))

# How many pancakes there are: the bits after the last one are all 0
stacksize(stack::Stack) = cld(64 - leading_zeros(stack), 4)

unpack(stack::Stack) = [pancake(stack, position) for position = 1:stacksize(stack)]

sortedstack(n) = pack(1:n)

# ---- Moves ----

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

# How many pancakes were flipped to go from a stack to another: up to the last different one
flipsize(from::Stack, to::Stack) = stacksize(from ⊻ to)

# ---- Heuristics ----

# There is a gap below a pancake if the sizes of the two neighbours aren't consecutive. The last
# pancake has a gap below it if it isn't the biggest one
function hasgap(stack::Stack, position)
  n = stacksize(stack)
  below = position == n ? n + 1 : pancake(stack, position + 1)
  return abs(pancake(stack, position) - below) != 1
end

# Fewest flips: the sorted stack has no gaps, and a flip only separates two neighbours, so each gap
# needs at least a flip
gaps(stack::Stack, goal::Stack) =
  count(position -> hasgap(stack, position), 1:stacksize(stack))

# Least effort: there has to be a flip for each gap, and all of them move at least 2 pancakes. One
# of them has to be as big as the pancakes above the deepest gap
function effort(stack::Stack, goal::Stack)
  deepest = findlast(position -> hasgap(stack, position), 1:stacksize(stack))
  isnothing(deepest) && return 0
  return max(deepest, 2) + 2(gaps(stack, goal) - 1)
end

# ---- Puzzle ----

"""
    Pancakes(sizes::AbstractVector; effort = false)
    Pancakes(count::Integer; effort = false, rng = Random.default_rng())

Sort a stack of up to 15 pancakes, with the smallest one on top, by flipping some of the ones on top
all together. The sizes go from 1 to the number of pancakes, starting from the top. With only their
number, the stack is random.

The solution has the fewest flips, or the fewest pancakes flipped in total if `effort` is `true`. The
second one is much harder: up to 10 pancakes are usually solved in less than a second.

The states are stacks packed in a `UInt64`. A move is how many pancakes are flipped.
"""
struct Pancakes <: Puzzle
  stack::Stack
  effort::Bool

  function Pancakes(sizes::AbstractVector; effort = false)
    1 <= length(sizes) <= 15 && sort(sizes) == 1:length(sizes) || throw(
      ArgumentError("expected all the sizes from 1 to the number of pancakes, up to 15"),
    )
    return new(pack(sizes), effort)
  end
end

Pancakes(count::Integer; effort = false, rng = Random.default_rng()) =
  Pancakes(randperm(rng, count); effort)

start(puzzle::Pancakes) = puzzle.stack
goal(puzzle::Pancakes) = sortedstack(stacksize(puzzle.stack))
neighbours(::Pancakes, stack) = flips(stack)
heuristic(puzzle::Pancakes) = puzzle.effort ? effort : gaps
options(puzzle::Pancakes) = puzzle.effort ? (; cost = flipsize) : (;)
moves(::Pancakes, path) = [flipsize(from, to) for (from, to) in zip(path, path[2:end])]

function showstate(io::IO, ::Pancakes, stack)
  n = stacksize(stack)
  lines =
    [string(lpad(size, 2), ' '^(n - size + 1), '='^(2size - 1)) for size in unpack(stack)]
  return print(io, join(lines, "\n"))
end

end # module
