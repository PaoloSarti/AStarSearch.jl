"""
    defaultcost(state, neighbor) -> Int64

Default cost function used by A* search. Returns 1 for any state transition,
making all moves equally costly. Override this for weighted edges.
"""
defaultcost(s1, s2) = one(Int64)

"""
    defaultheuristic(state, goal) -> Int64

Default heuristic function used by A* search. Always returns 0, effectively
reducing A* to Dijkstra's algorithm (or Breadth-First Search with unit costs).
Override this with a problem-specific heuristic for better performance.
"""
defaultheuristic(state, goal) = zero(Int64)

"""
    defaultisgoal(state, goal) -> Bool

Default goal test function used by A* search. Uses `==` to compare states.
Override this for custom goal conditions or pattern matching.
"""
defaultisgoal(state, goal) = state == goal

"""
    reconstructpath(node) -> Vector

Reconstructs the solution path by following parent pointers from the goal node
back to the start node. Returns a vector of states in start-to-goal order.

# Arguments
- `node`: The final node (usually goal node) from which to reconstruct the path

# Returns
- Vector of states representing the path from start to the final node
"""
function reconstructpath(n)
  res = [n.data]
  # keep the parent in a local variable, so that the compiler knows it isn't `nothing`
  parent = n.parent
  while !isnothing(parent)
    push!(res, parent.data)
    parent = parent.parent
  end
  return reverse!(res)
end

# `key` was called `hashfn` until version 0.10
_choosekey(key, ::Nothing) = key

function _choosekey(key, hashfn)
  if key !== identity
    throw(ArgumentError("`hashfn` is the old name of `key`, use only `key`"))
  end
  Base.depwarn("the `hashfn` argument is deprecated, use `key` instead", :hashfn)
  return hashfn
end

# The cost of a move. The searches would silently return a wrong path if it was negative, and they
# might not end if it was NaN: this comparison is false in both cases.
# It takes the cost and not the function, because Julia doesn't specialize the searches on functions
# that they only pass to others: it would make them up to 15 times slower
@inline function _checkcost(cost, state, neighbour)
  cost >= zero(cost) || _invalidcost(state, neighbour, cost)
  return cost
end

@noinline function _invalidcost(state, neighbour, cost)
  throw(
    ArgumentError(
      "the cost to go from $state to $neighbour is $cost, but costs can't be negative or NaN",
    ),
  )
end

# The heuristic multiplied by the weight. The weight comes from `_checkweight`, so the result is
# never a small integer, that could overflow when the costs are added to it
_weighted(heuristic, weight) =
  (state, goal) -> _weightedestimate(heuristic, weight, state, goal)

@inline function _weightedestimate(heuristic, weight, state, goal)
  h = heuristic(state, goal)
  isnan(h) && _invalidheuristic(state)
  weighted = weight * h
  # an infinite heuristic with a weight of 0
  return isnan(weighted) ? oftype(weighted, h) : weighted
end

@noinline _invalidheuristic(state) =
  throw(ArgumentError("the heuristic of $state is NaN, but it has to be a number"))

function _checkweight(weight)
  weight >= 0 || throw(ArgumentError("the weight can't be negative or NaN, got $weight"))
  # small integers become `Int64`
  return first(promote(weight, one(Int64)))
end
