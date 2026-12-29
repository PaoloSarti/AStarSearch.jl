# Pancake sorting
#
# A stack of pancakes, all with a different size, has to be sorted with the smallest one on top.
# The only move is to put a spatula somewhere in the stack, and to flip all the pancakes above it.
#
# There are two versions: the fewest flips, and the least effort, where flipping more pancakes
# costs more.

using Random
using AStarSearch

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

# ---- Solver ----

random_stack(n; seed = nothing) =
  pack(randperm(isnothing(seed) ? Random.default_rng() : MersenneTwister(seed), n))

# Print each stack with the pancakes that have to be flipped, that are the ones before the |
function show_solution(path)
  for (from, to) in zip(path, path[2:end])
    sizes = unpack(from)
    count = flipsize(from, to)
    println(join(sizes[1:count], " "), " | ", join(sizes[(count + 1):end], " "))
  end
  println(join(unpack(path[end]), " "))
  return nothing
end

if abspath(PROGRAM_FILE) == @__FILE__
  start = random_stack(12; seed = 1)
  goal = sortedstack(12)

  result = astar(flips, start, goal; heuristic = gaps)
  println("Fewest flips: $(result.cost), states explored: $(result.closedsetsize)")
  show_solution(result.path)

  println("\nLeast effort")
  for timeout in (0.01, 0.1, 1.0, 10.0)
    res = anytime_astar(flips, start, goal; heuristic = effort, cost = flipsize, timeout)
    println(
      "after $timeout s: $(res.status), $(res.cost) pancakes flipped, ",
      "at most $(round(res.bound, digits = 2)) times the best",
    )
  end
end
