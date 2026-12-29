# Tower of Hanoi with four pegs
#
# A tower of discs has to be moved from the first peg to the last one. Only the disc on top of a
# peg can be moved, and never on top of a smaller one. With three pegs the best solution is well
# known, with four it is much shorter and there is no simple rule to find the best moves.

using AStarSearch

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

# Pattern databases: split the discs in two groups, the `small` smallest ones and the others. The
# moves of a group are at least the ones needed if the other didn't exist, and each move belongs to
# only one group, so they can be summed. It is only valid to reach the last peg
function hanoiheuristic(discs, small = min(discs - 1, 8))
  smalltable = distances(small)
  bigtable = distances(discs - small)
  mask = lastpeg(small)
  return (state, goal) ->
    Int(smalltable[(state & mask) + 1]) + Int(bigtable[(state >> 2small) + 1])
end

# ---- Solver ----

# Any search function of the package can be used
function solvehanoi(discs; search = astar, kwargs...)
  return search(
    state -> hanoimoves(state, discs),
    firstpeg(discs),
    lastpeg(discs);
    heuristic = hanoiheuristic(discs),
    kwargs...,
  )
end

function show_solution(path, discs)
  for (i, (from, to)) in enumerate(zip(path, path[2:end]))
    disc = findfirst(disc -> peg(from, disc) != peg(to, disc), 1:discs)
    println("Move $i: disc $disc from peg $(peg(from, disc) + 1) to $(peg(to, disc) + 1)")
  end
  return nothing
end

if abspath(PROGRAM_FILE) == @__FILE__
  show_solution(solvehanoi(5).path, 5)
  println()
  for discs = 6:11
    elapsed = @elapsed res = solvehanoi(discs)
    println(
      "$discs discs: $(res.cost) moves, states explored: $(res.closedsetsize), ",
      "$(round(elapsed, digits = 2)) s",
    )
  end
end
