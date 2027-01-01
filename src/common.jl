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

# The states from the start to the one of `node`, following the parents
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

# The limits on the cost of the paths to look for
struct CostLimits{TMax, TUpper}
  # the paths can cost up to this
  maxcost::TMax
  # they have to cost less than this. Unlike `maxcost`, it is also compared with the estimated total
  # cost, to ignore the states that can only lead to paths that aren't cheaper
  upperbound::TUpper

  function CostLimits(maxcost, upperbound)
    isnan(maxcost) && throw(ArgumentError("the maxcost can't be NaN"))
    isnan(upperbound) && throw(ArgumentError("the upperbound can't be NaN"))
    return new{typeof(maxcost), typeof(upperbound)}(maxcost, upperbound)
  end
end

# Whether a path that already costs `g` is over the limits
@inline _isover(limits::CostLimits, g) =
  g > limits.maxcost || (limits.upperbound < Inf && g >= limits.upperbound)

# Whether no path that goes through a state can cost less than the upper bound. `h` must not be
# multiplied by the weight. If this is false `g` is lower than the bound too, even if `h` is negative.
# It isn't needed for a cheaper path to a state that already passed this check.
# The first comparison is only there because it is faster than the other one, that is between
# different types when the costs are integers and there isn't a bound
@inline _isuseless(limits::CostLimits, g, h) =
  limits.upperbound < Inf && g + max(h, zero(h)) >= limits.upperbound

# Whether the limits could have cut the paths that go through a state reached with an expensive path,
# but not the ones that go through it after a cheaper one
_islimited(limits::CostLimits) = limits.maxcost < Inf || limits.upperbound < Inf

# The time when a search starts, if the timeout is valid: it would be ignored if it was NaN
function _starttime(timeout)
  isnan(timeout) && throw(ArgumentError("the timeout can't be NaN"))
  return time()
end

# The heuristic without the weight. The result is never a small integer, that could overflow when
# the costs are added to it
_checked(heuristic) = (state, goal) -> _checkedestimate(heuristic, state, goal)

@inline function _checkedestimate(heuristic, state, goal)
  h = heuristic(state, goal)
  isnan(h) && _invalidheuristic(state)
  return one(Int64) * h
end

# The weight comes from `_checkweight`
@inline function _applyweight(weight, h)
  weighted = weight * h
  # an infinite heuristic with a weight of 0
  return isnan(weighted) ? oftype(weighted, h) : weighted
end

@noinline _invalidheuristic(state) =
  throw(ArgumentError("the heuristic of $state is NaN, but it has to be a number"))

function _checkweight(weight)
  # with an infinite one every state would look like a dead end
  0 <= weight < Inf ||
    throw(ArgumentError("the weight has to be at least 0 and finite, got $weight"))
  # small integers become `Int64`
  return first(promote(weight, one(Int64)))
end
