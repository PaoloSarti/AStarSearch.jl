struct UninformedSearchNode{TState, TCost <: Number}
  data::TState
  g::TCost
  depth::Int64
  parent::Union{UninformedSearchNode{TState, TCost}, Nothing}
end

function _uninformedresult(
  status,
  node::UninformedSearchNode{TState, TCost},
  search_state,
) where {TState, TCost}
  return AStarResult{TState, TCost}(
    status,
    reconstructpath(node),
    node.g,
    length(search_state.closedset) + search_state.expanded,
    length(search_state.openset),
  )
end

# Run a search with the given cost type, starting again with a wider one if needed, like
# `_astar_with_cost_type`. `params` are the other arguments of `search`
function _uninformed(search, ::Type{TCost}, params::Tuple) where {TCost}
  res = search(TCost, params...)
  if res isa WidenCost
    return _uninformed(search, _costtype(res), params)
  end
  return res
end

# When a state was expanded
struct UninformedVisit{TCost <: Number}
  depth::Int64
  g::TCost
  # the lowest `g` of all the times that it was expanded
  lowest::TCost
end

mutable struct DepthFirstSearchState{TState, TCost <: Number, TKey}
  # last in, first out
  const openset::Vector{UninformedSearchNode{TState, TCost}}
  # the last time that each state was expanded
  const closedset::Dict{TKey, UninformedVisit{TCost}}
  # how many states were expanded, only counted without the closed set
  expanded::Int64
end

# With a limit on the depth or on the cost, a state already expanded has to be expanded again
# when it is reached with fewer steps or a lower cost, because more of its descendants are now
# within the limit
function _isclosed(search_state::DepthFirstSearchState, statekey, node, limits, maxdepth)
  visit = get(search_state.closedset, statekey, nothing)
  return !isnothing(visit) &&
         (maxdepth >= typemax(Int64) || visit.depth <= node.depth) &&
         (!_islimited(limits) || visit.g <= node.g)
end

# Returns the result, or the wider cost type that is needed, and whether some states were ignored
# because they were deeper than `maxdepth`
function _depthfirst!(
  search_state::DepthFirstSearchState{TState, TCost, TKey},
  neighbours,
  goal,
  cost,
  isgoal,
  key,
  start_time,
  timeout,
  limits,
  maxdepth,
  enable_closedset,
) where {TState, TCost, TKey}
  openset = search_state.openset
  closedset = search_state.closedset
  start_node = first(openset)
  cutoff = false

  while !isempty(openset)
    node = pop!(openset)
    if isgoal(node.data, goal) && node.g < limits.upperbound
      return _uninformedresult(:success, node, search_state), cutoff
    end

    if timeout < Inf && time() - start_time >= timeout
      return _uninformedresult(:timeout, node, search_state), cutoff
    end

    if enable_closedset
      node_key = key(node.data)
      # the same state can be pushed more than once before being expanded
      _isclosed(search_state, node_key, node, limits, maxdepth) && continue
      previous = get(closedset, node_key, nothing)
      lowest = isnothing(previous) ? node.g : min(previous.lowest, node.g)
      closedset[node_key] = UninformedVisit{TCost}(node.depth, node.g, lowest)
    else
      search_state.expanded += 1
    end

    firstneighbour = length(openset) + 1
    for neighbour in neighbours(node.data)
      g = node.g + _checkcost(cost(node.data, neighbour), node.data, neighbour)
      GCost = promote_type(TCost, typeof(g))
      if GCost !== TCost
        return WidenCost{GCost}(), cutoff
      end

      if _isover(limits, g)
        continue
      end

      neighbour_node =
        UninformedSearchNode{TState, TCost}(neighbour, g, node.depth + 1, node)
      if enable_closedset &&
         _isclosed(search_state, key(neighbour), neighbour_node, limits, maxdepth)
        continue
      end
      if neighbour_node.depth > maxdepth
        cutoff = true
        continue
      end
      push!(openset, neighbour_node)
    end
    # the last one is expanded first: reverse them to visit the neighbours in order
    reverse!(openset, firstneighbour)
  end

  return _uninformedresult(:nopath, start_node, search_state), cutoff
end

function _depthfirststate(::Type{TCost}, start::TState, ::TKey) where {TCost, TState, TKey}
  return DepthFirstSearchState{TState, TCost, TKey}(
    [UninformedSearchNode{TState, TCost}(start, zero(TCost), 0, nothing)],
    Dict{TKey, UninformedVisit{TCost}}(),
    0,
  )
end

function _depthfirst(
  ::Type{TCost},
  neighbours,
  start,
  goal,
  cost,
  isgoal,
  key,
  start_time,
  timeout,
  limits,
  maxdepth,
  enable_closedset,
) where {TCost}
  res, _ = _depthfirst!(
    _depthfirststate(TCost, start, key(start)),
    neighbours,
    goal,
    cost,
    isgoal,
    key,
    start_time,
    timeout,
    limits,
    maxdepth,
    enable_closedset,
  )
  return res
end

"""
Execute a depth-first search given the neighbours function, a start and a goal.
It takes the same arguments as [`astar`](@ref), but `heuristic`, `reopen_closedset` and `weight`
have no effect, and `cost` is only used for `maxcost`, `upperbound` and for the cost of the
returned path: the search doesn't try to lower it.
Use the `maxdepth` parameter to limit the search to a certain depth.

# References
- Tarjan, R. (1972). [Depth-First Search and Linear Graph Algorithms](https://doi.org/10.1137/0201010). SIAM Journal on Computing 1(2), 146-160
"""
function depthfirst(
  neighbours,
  start,
  goal;
  heuristic = defaultheuristic,
  cost = defaultcost,
  isgoal = defaultisgoal,
  key = identity,
  timeout = Inf,
  maxcost = Inf,
  upperbound = Inf,
  enable_closedset = true,
  reopen_closedset = false,
  weight = 1,
  maxdepth = typemax(Int64),
  hashfn = nothing,
)
  return _uninformed(
    _depthfirst,
    Int64,
    (
      neighbours,
      start,
      goal,
      cost,
      isgoal,
      _choosekey(key, hashfn),
      _starttime(timeout),
      timeout,
      CostLimits(maxcost, upperbound),
      maxdepth,
      enable_closedset,
    ),
  )
end

# Whether two searches with different limits on the depth expanded the same states. With a limit on
# the cost their lowest costs have to be the same too, otherwise the next search could reach more
function _samestates(closedset, previous, limits)
  length(closedset) == length(previous) || return false
  return !_islimited(limits) ||
         all(((statekey, visit),) -> previous[statekey].lowest == visit.lowest, closedset)
end

function _iterative_deepening(
  ::Type{TCost},
  neighbours,
  start,
  goal,
  cost,
  isgoal,
  key,
  start_time,
  timeout,
  limits,
  maxdepth,
  enable_closedset,
) where {TCost}
  start_key = key(start)
  search_state = _depthfirststate(TCost, start, start_key)
  res = _uninformedresult(:nopath, only(search_state.openset), search_state)
  depth = 0
  while depth <= maxdepth
    previous = search_state.closedset
    search_state = _depthfirststate(TCost, start, start_key)
    res, cutoff = _depthfirst!(
      search_state,
      neighbours,
      goal,
      cost,
      isgoal,
      key,
      start_time,
      timeout,
      limits,
      depth,
      enable_closedset,
    )
    if res isa WidenCost || res.status != :nopath
      return res
    end
    # the closed set contains every state within `depth` steps from the start
    if !cutoff ||
       (enable_closedset && _samestates(search_state.closedset, previous, limits))
      return res
    end
    depth += 1
  end
  return res
end

"""
Execute iteratively a depth first search starting from depth 0 to maxdepth.
The path found has the minimum number of steps. The search ends with `:nopath` as soon as
increasing the depth can't reach any new state. If `enable_closedset` is false this is only
guaranteed when the state space has no loops.

It takes the same arguments as [`astar`](@ref), but `heuristic`, `reopen_closedset` and `weight`
have no effect, and `cost` is only used for `maxcost`, `upperbound` and for the cost of the
returned path: with costs that aren't all the same, there could be a cheaper path with more steps.

# References
- Korf, R. E. (1985). [Depth-first iterative-deepening: An optimal admissible tree search](https://doi.org/10.1016/0004-3702%2885%2990084-0). Artificial Intelligence 27(1), 97-109
"""
function iterative_deepening(
  neighbours,
  start,
  goal;
  heuristic = defaultheuristic,
  cost = defaultcost,
  isgoal = defaultisgoal,
  key = identity,
  timeout = Inf,
  maxcost = Inf,
  upperbound = Inf,
  enable_closedset = true,
  reopen_closedset = false,
  weight = 1,
  maxdepth = typemax(Int64),
  hashfn = nothing,
)
  return _uninformed(
    _iterative_deepening,
    Int64,
    (
      neighbours,
      start,
      goal,
      cost,
      isgoal,
      _choosekey(key, hashfn),
      _starttime(timeout),
      timeout,
      CostLimits(maxcost, upperbound),
      maxdepth,
      enable_closedset,
    ),
  )
end

mutable struct BreadthFirstSearchState{TState, TCost <: Number, TKey}
  # first in, first out. Removing the first element of a vector doesn't move the others
  const openset::Vector{UninformedSearchNode{TState, TCost}}
  # lowest cost at which each state was expanded
  const closedset::Dict{TKey, TCost}
  # same as the one of `DepthFirstSearchState`
  expanded::Int64
end

# The states are expanded from the closest to the start, so only a limit on the cost can require to
# expand one of them again
function _isclosed(search_state::BreadthFirstSearchState, statekey, g, limits)
  closed_g = get(search_state.closedset, statekey, nothing)
  return !isnothing(closed_g) && (!_islimited(limits) || closed_g <= g)
end

function _breadthfirst(
  ::Type{TCost},
  neighbours,
  start::TState,
  goal,
  cost,
  isgoal,
  key,
  start_time,
  timeout,
  limits,
  maxdepth,
  enable_closedset,
) where {TCost, TState}
  start_node = UninformedSearchNode{TState, TCost}(start, zero(TCost), 0, nothing)
  search_state = BreadthFirstSearchState([start_node], Dict{typeof(key(start)), TCost}(), 0)
  openset = search_state.openset

  while !isempty(openset)
    node = popfirst!(openset)
    if isgoal(node.data, goal) && node.g < limits.upperbound
      return _uninformedresult(:success, node, search_state)
    end

    if timeout < Inf && time() - start_time >= timeout
      return _uninformedresult(:timeout, node, search_state)
    end

    if enable_closedset
      node_key = key(node.data)
      # the same state can be pushed more than once before being expanded
      _isclosed(search_state, node_key, node.g, limits) && continue
      search_state.closedset[node_key] = node.g
    else
      search_state.expanded += 1
    end

    new_depth = node.depth + 1
    new_depth > maxdepth && continue
    for neighbour in neighbours(node.data)
      g = node.g + _checkcost(cost(node.data, neighbour), node.data, neighbour)
      GCost = promote_type(TCost, typeof(g))
      if GCost !== TCost
        return WidenCost{GCost}()
      end

      if _isover(limits, g) ||
         (enable_closedset && _isclosed(search_state, key(neighbour), g, limits))
        continue
      end
      push!(openset, UninformedSearchNode{TState, TCost}(neighbour, g, new_depth, node))
    end
  end

  return _uninformedresult(:nopath, start_node, search_state)
end

"""
Executes a breadth first search given the neighbours function, the start and goal state.
The path found has the minimum number of steps. Use the `maxdepth` parameter to limit the search to
a certain depth.

It takes the same arguments as [`astar`](@ref), but `heuristic`, `reopen_closedset` and `weight`
have no effect, and `cost` is only used for `maxcost`, `upperbound` and for the cost of the
returned path: with costs that aren't all the same, there could be a cheaper path with more steps.

# References
- Moore, E. F. (1959). The shortest path through a maze. Proceedings of the International Symposium on the Theory of Switching, Part II, 285-292
"""
function breadthfirst(
  neighbours,
  start,
  goal;
  heuristic = defaultheuristic,
  cost = defaultcost,
  isgoal = defaultisgoal,
  key = identity,
  timeout = Inf,
  maxcost = Inf,
  upperbound = Inf,
  enable_closedset = true,
  reopen_closedset = false,
  weight = 1,
  maxdepth = typemax(Int64),
  hashfn = nothing,
)
  return _uninformed(
    _breadthfirst,
    Int64,
    (
      neighbours,
      start,
      goal,
      cost,
      isgoal,
      _choosekey(key, hashfn),
      _starttime(timeout),
      timeout,
      CostLimits(maxcost, upperbound),
      maxdepth,
      enable_closedset,
    ),
  )
end
