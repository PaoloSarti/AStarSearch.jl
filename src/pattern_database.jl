"""
    PatternDatabase(neighbours, goal; index, size, predecessors = neighbours, cost = defaultcost, type = UInt8)

A table with the exact cost to reach the goal in a simplified version of a problem, to be used
as a heuristic for the complete one. It is computed once, and then each estimate is just a lookup.

A pattern is what remains of a state when some of its details are ignored, for example the cells
of just a few tiles of a puzzle. If each move of the problem is also a move between patterns with
the same cost, or a lower one, the cost in the table is never more than the real one, and it is a
consistent heuristic.

The table is filled with a search that starts from the goal and goes backwards, until it finds all
the patterns that can reach it.

# Arguments
- `neighbours`: Function that takes a pattern and returns the ones reachable with a move
- `goal`: Pattern of the goal

# Keyword Arguments
- `index`: Function that takes a pattern and returns its position in the table, from 1 to `size`.
  Different patterns must have different positions. See [`permutationindex`](@ref) for the
  patterns made of pieces in different places
- `size`: Number of entries of the table
- `predecessors`: Function that takes a pattern and returns the ones that can reach it with a move.
  It is only needed if some moves can't be undone
- `cost`: Function that takes a pattern and one of its neighbours and returns the cost of the move,
  that can also be 0
- `type`: Type of the entries of the table. The default needs one byte for each entry, and costs that
  are integers lower than 255

# Usage
`database(pattern)` returns the cost to reach the goal from a pattern. If the goal can't be reached
it returns `typemax(type)`: if `type` is `Int64`, replace it with `Inf` in the heuristic, because
adding a cost to it would overflow. The table is in the `costs` field.

To combine more databases in a heuristic:
- The maximum of their costs is always valid
- The sum is better, but it is only valid if no move is paid by more than one database. For example,
  each one can only count the moves of its own tiles, and give a cost of 0 to the others

# Example
```julia
# a robot on a 100x100 grid, that also has other things to do: the pattern is just its position
moves((x, y)) = [(a, b) for (a, b) in ((x + 1, y), (x - 1, y), (x, y + 1), (x, y - 1)) if 1 <= a <= 100 && 1 <= b <= 100]
database = PatternDatabase(moves, (1, 1); index = ((x, y),) -> x + 100(y - 1), size = 100^2)
database((3, 4)) # 5
heuristic(state, goal) = database(state.position)
```

# References
- Culberson, J. C. and Schaeffer, J. (1998). [Pattern Databases](https://doi.org/10.1111/0824-7935.00065). Computational Intelligence 14(3), 318-334
- Korf, R. E. (1997). [Finding Optimal Solutions to Rubik's Cube Using Pattern Databases](https://cdn.aaai.org/AAAI/1997/AAAI97-109.pdf). Proceedings of the 14th National Conference on Artificial Intelligence, 700-705
- Korf, R. E. and Felner, A. (2002). [Disjoint pattern database heuristics](https://doi.org/10.1016/S0004-3702%2801%2900092-3). Artificial Intelligence 134(1-2), 9-22
- Felner, A., Korf, R. E. and Hanan, S. (2004). [Additive Pattern Database Heuristics](https://doi.org/10.1613/jair.1480). Journal of Artificial Intelligence Research 22, 279-318
"""
struct PatternDatabase{TIndex, TCost <: Real}
  index::TIndex
  costs::Vector{TCost}
end

function PatternDatabase(
  neighbours,
  goal;
  index,
  size,
  predecessors = neighbours,
  cost = defaultcost,
  type::Type{<:Real} = UInt8,
)
  costs = fill(typemax(type), size)
  _fillcosts!(costs, predecessors, goal, index, cost)
  return PatternDatabase(index, costs)
end

(database::PatternDatabase)(pattern) = _widecost(database.costs[database.index(pattern)])

# The entries are small to save memory, but sums of them have to fit
_widecost(cost::Integer) = Int64(cost)
_widecost(cost) = cost

# Dijkstra's algorithm. The patterns to visit are grouped by cost: usually there are few different
# costs, so this is much faster than a heap with an entry for each pattern, and the patterns already
# visited don't take memory
function _fillcosts!(costs::Vector{T}, predecessors, goal, index, cost) where {T}
  current = _widecost(zero(T))
  groups = Dict(current => [goal])
  waiting = OpenHeap{typeof(current)}() # the costs in `groups`
  heappush!(waiting, current)
  costs[index(goal)] = current
  # the moves of a pattern: the previous one, its position in the table and the cost through it
  moves = Tuple{typeof(goal), Int64, typeof(current)}[]
  knowncosts = T[]
  while !isempty(waiting)
    current = heappop!(waiting)
    group = groups[current]
    while !isempty(group) # moves that cost 0 add patterns to it
      pattern = pop!(group)
      # found again with a lower cost
      costs[index(pattern)] < current && continue
      empty!(moves)
      for previous in predecessors(pattern)
        newcost =
          oftype(current, current + _checkcost(cost(previous, pattern), previous, pattern))
        push!(moves, (previous, index(previous), newcost))
      end
      # Read all the costs together: large tables aren't in the cache of the processor, that can
      # wait for many reads at the same time only if there is nothing else to do between them. With
      # 40 million patterns it is 3 times faster
      resize!(knowncosts, length(moves))
      for (i, (_, position, _)) in enumerate(moves)
        knowncosts[i] = costs[position]
      end
      for (knowncost, (previous, position, newcost)) in zip(knowncosts, moves)
        if newcost >= knowncost
          # `typemax(T)` is for the patterns not found yet
          knowncost == typemax(T) < Inf && _toolarge(T, newcost)
          continue
        end
        # two moves can lead to the same pattern
        newcost < costs[position] || continue
        costs[position] = newcost
        push!(get!(() -> _newgroup!(waiting, newcost, group), groups, newcost), previous)
      end
    end
    delete!(groups, current)
  end
  return costs
end

@noinline _toolarge(T, cost) =
  throw(ArgumentError("the cost $cost doesn't fit in $T, use a larger `type`"))

function _newgroup!(waiting, cost, group)
  heappush!(waiting, cost)
  return empty(group)
end

"""
    permutationindex(places, n)

Position of `places`, that are different numbers from 0 to `n - 1`, among all the ways to choose
that many different places in order, starting from 1. Use [`permutationcount`](@ref) to know how
many there are.

It is meant to be the `index` of a [`PatternDatabase`](@ref) where the pattern says in which place
each piece is: compared with giving a number from 0 to `n - 1` to each piece there are no unused
entries. `places` can be any collection, but tuples are faster.

# Example
```julia
permutationindex((0, 1), 3) # 1
permutationindex((0, 2), 3) # 2
permutationindex((2, 1), 3) # 6, the last one
```
"""
@inline permutationindex(places, n) =
  n <= 64 ? _permutationindex(_usedbits, places, n) :
  _permutationindex(_usedlist, places, n)

# `countused(places, i, used, place)` returns how many of the places before the i-th one are lower
# than it, and the new value of `used`
@inline function _permutationindex(countused, places, n)
  used = UInt64(0)
  index = 0
  free = n
  for (i, place) in enumerate(places)
    lower, used = countused(places, i, used, place)
    # the place becomes its position among the ones that are still free
    index = index * free + Int(place) - lower
    free -= 1
  end
  return index + 1
end

# One bit for each place, much faster but limited to 64 places
@inline function _usedbits(places, i, used, place)
  bit = UInt64(1) << (place & 63)
  return count_ones(used & (bit - 1)), used | bit
end

_usedlist(places, i, used, place) = (count(<(place), Iterators.take(places, i - 1)), used)

"""
    permutationcount(k, n)

Number of ways to choose `k` different places among `n`, in order: the highest value of
[`permutationindex`](@ref).
"""
permutationcount(k, n) = prod((n - k + 1):n; init = 1)
