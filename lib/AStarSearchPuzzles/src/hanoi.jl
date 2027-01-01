# Tower of Hanoi with four pegs
#
# A tower of discs has to be moved from the first peg to the last one. Only the disc on top of a
# peg can be moved, and never on top of a smaller one. With three pegs the best solution is well
# known, with four it is much shorter and there is no simple rule to find the best moves.

module HanoiPuzzle

import ..AStarSearchPuzzles: Puzzle, goal, heuristic, moves, neighbours, showstate, start

"""
    Hanoi(discs)

The Tower of Hanoi with four pegs: move all the discs, up to 32, from the first peg to the last one,
without ever putting a disc on a smaller one.

A state is a `UInt64` with the peg of each disc, and the heuristic is made of two pattern databases.
A move is a pair, `disc => peg`: the discs are numbered from the smallest one, the pegs from 1 to 4.
"""
struct Hanoi <: Puzzle
  discs::Int

  function Hanoi(discs)
    1 <= discs <= 32 || throw(ArgumentError("expected from 1 to 32 discs"))
    return new(discs)
  end
end

# ---- State representation ----

# The peg of each disc, from 0 to 3, in 2 bits. Discs are numbered from 1, the smallest, that is
# in the lowest bits. A state can have up to 32 discs
const Discs = UInt64

peg(state::Discs, disc) = (state >> 2(disc - 1)) % Int & 3

firstpeg(discs) = zero(Discs)
lastpeg(discs) = one(Discs) << 2discs - one(Discs)

# ---- Moves ----

function hanoimoves(state::Discs, discs)
  states = Discs[]
  # pegs that have a smaller disc on top, one bit each
  covered = 0
  for disc = 1:discs
    from = peg(state, disc)
    if (covered >> from) & 1 == 0
      for to = 0:3
        if to != from && (covered >> to) & 1 == 0
          push!(states, state ⊻ Discs(from ⊻ to) << 2(disc - 1))
        end
      end
      covered |= 1 << from
    end
  end
  return states
end

# ---- Heuristic ----

# Moves needed to bring all the discs to the last peg from every state, with a breadth first
# search from the goal. The moves can be done backwards too, so the distances are the same
function distances(discs)
  table = fill(typemax(UInt8), 4^discs)
  table[lastpeg(discs) + 1] = 0
  queue = [lastpeg(discs)]
  for state in queue # it grows during the loop
    for next in hanoimoves(state, discs)
      if table[next + 1] == typemax(UInt8)
        table[next + 1] = table[state + 1] + 1
        push!(queue, next)
      end
    end
  end
  return table
end

# The discs are split in groups of consecutive ones, from the smallest: the first has `small` of them,
# and the others up to `largest`, because their tables have 4^largest entries
function groupsizes(discs, small, largest)
  sizes = [small]
  while sum(sizes) < discs
    push!(sizes, min(discs - sum(sizes), largest))
  end
  return sizes
end

# Pattern databases: the moves of a group are at least the ones needed if the others didn't exist, and
# each move belongs to only one group, so they can be summed. It is only valid to reach the last peg
function hanoiheuristic(discs, small = min(discs - 1, 8); largest = 12)
  sizes = groupsizes(discs, small, largest)
  tables = Dict(size => distances(size) for size in unique(sizes))
  # each group with the number of its first bit in the state
  groups = [
    (; table = tables[size], mask = lastpeg(size), shift) for
    (size, shift) in zip(sizes, 2 .* (cumsum(sizes) .- sizes))
  ]
  return (state, goal) ->
    sum(group -> Int(group.table[((state >> group.shift) & group.mask) + 1]), groups)
end

# ---- Puzzle ----

start(puzzle::Hanoi) = firstpeg(puzzle.discs)
goal(puzzle::Hanoi) = lastpeg(puzzle.discs)
neighbours(puzzle::Hanoi, state) = hanoimoves(state, puzzle.discs)
heuristic(puzzle::Hanoi) = hanoiheuristic(puzzle.discs)

function moves(puzzle::Hanoi, path)
  return map(zip(path, path[2:end])) do (from, to)
    disc = findfirst(disc -> peg(from, disc) != peg(to, disc), 1:(puzzle.discs))
    return disc => peg(to, disc) + 1
  end
end

# A line for each peg, with its discs from the bottom
function showstate(io::IO, puzzle::Hanoi, state)
  lines = map(1:4) do p
    discs = filter(disc -> peg(state, disc) + 1 == p, (puzzle.discs):-1:1)
    return join([p; "|"; discs], " ")
  end
  return print(io, join(lines, "\n"))
end

end # module
