"""
    UninformedSearchResult{TState, TCost}

Result of an uninformed search algorithm (depth-first, breadth-first, or iterative deepening).

# Fields
- `status::Symbol`: Search result - `:success`, `:timeout`, or `:nopath`
- `path::Vector{TState}`: Sequence of states from start to goal (or best found)
- `cost::TCost`: Total cost of the path. These searches don't try to lower it, so there could be a cheaper path
- `closedsetsize::Int64`: Number of states explored (size of closed set)
- `opensetsize::Int64`: Number of states still to explore when search ended
"""
struct UninformedSearchResult{TState, TCost <: Number}
  status::Symbol
  path::Vector{TState}
  cost::TCost
  closedsetsize::Int64
  opensetsize::Int64
end

# The costs are only added at the end, because they don't change which path is found
function _pathcost(cost, path)
  length(path) == 1 && return zero(Int64)
  return sum(
    _checkcost(cost(path[i], path[i + 1]), path[i], path[i + 1]) for
    i = 1:(length(path) - 1)
  )
end

function _uninformedresult(status, path, cost, search_state)
  return UninformedSearchResult(
    status,
    path,
    _pathcost(cost, path),
    length(search_state.closedset),
    length(search_state.openset),
  )
end

struct UninformedSearchNode{TState}
  data::TState
  depth::Int64
  parent::Union{UninformedSearchNode{TState}, Nothing}
end

mutable struct DepthFirstSearchState{TState, TKey}
  # last in, first out
  openset::Vector{UninformedSearchNode{TState}}
  # minimum depth at which each state was expanded
  closedset::Dict{TKey, Int64}
  start_time::Float64
  # true if some states were ignored because they were deeper than maxdepth
  cutoff::Bool
end

# If the depth is limited, a state already expanded has to be expanded again when it is
# reached at a lower depth, because more of its descendants are now within the limit
function _isclosed(search_state::DepthFirstSearchState, statekey, depth, maxdepth)
  closed_depth = get(search_state.closedset, statekey, nothing)
  return !isnothing(closed_depth) && (maxdepth >= typemax(Int64) || closed_depth <= depth)
end

function _depthfirst!(
  search_state::DepthFirstSearchState{TState, TKey},
  neighbours,
  start,
  goal,
  cost,
  isgoal,
  key,
  timeout,
  maxdepth,
  enable_closedset,
) where {TState, TKey}
  while !isempty(search_state.openset)
    node = pop!(search_state.openset)
    node_data = node.data
    if isgoal(node_data, goal)
      return _uninformedresult(:success, reconstructpath(node), cost, search_state)
    end

    if timeout < Inf && time() - search_state.start_time >= timeout
      return _uninformedresult(:timeout, reconstructpath(node), cost, search_state)
    end

    if enable_closedset
      node_key = key(node_data)
      # the same state can be pushed more than once before being expanded
      _isclosed(search_state, node_key, node.depth, maxdepth) && continue
      search_state.closedset[node_key] = node.depth
    end

    neighbours_data = collect(neighbours(node_data))
    # reverse so that the neighbours are checked in order
    reverse!(neighbours_data)
    for neighbour in neighbours_data
      new_depth = node.depth + 1
      if enable_closedset && _isclosed(search_state, key(neighbour), new_depth, maxdepth)
        continue
      end
      if new_depth > maxdepth
        search_state.cutoff = true
        continue
      end

      neighbour_node = UninformedSearchNode(neighbour, new_depth, node)
      push!(search_state.openset, neighbour_node)
    end
  end

  return _uninformedresult(:nopath, [start], cost, search_state)
end

"""
Execute a depth-first search given the neighbours function, a start and a goal.
It takes the same arguments as [`astar`](@ref), but `heuristic`, `maxcost`, `reopen_closedset` and
`weight` have no effect, and `cost` is only used for the cost of the returned path: the
search doesn't try to lower it.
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
  enable_closedset = true,
  reopen_closedset = false,
  weight = 1,
  maxdepth = typemax(Int64),
  hashfn = nothing,
)
  key = _choosekey(key, hashfn)
  res, _ = _depthfirst(
    neighbours,
    start,
    goal,
    cost,
    isgoal,
    key,
    timeout,
    maxdepth,
    enable_closedset,
  )
  return res
end

# Also returns whether some states were ignored because of `maxdepth`
function _depthfirst(
  neighbours,
  start,
  goal,
  cost,
  isgoal,
  key,
  timeout,
  maxdepth,
  enable_closedset,
)
  start_time = time()
  start_key = key(start)

  start_node = UninformedSearchNode(start, 0, nothing)
  search_state =
    DepthFirstSearchState([start_node], Dict{typeof(start_key), Int64}(), start_time, false)

  res = _depthfirst!(
    search_state,
    neighbours,
    start,
    goal,
    cost,
    isgoal,
    key,
    timeout,
    maxdepth,
    enable_closedset,
  )
  return res, search_state.cutoff
end

"""
Execute iteratively a depth first search starting from depth 0 to maxdepth.
The path found has the minimum number of steps. The search ends with `:nopath` as soon as
increasing the depth can't reach any new state. If `enable_closedset` is false this is only
guaranteed when the state space has no loops.

It takes the same arguments as [`astar`](@ref), but `heuristic`, `maxcost`, `reopen_closedset` and
`weight` have no effect, and `cost` is only used for the cost of the returned path: with
costs that aren't all the same, there could be a cheaper path with more steps.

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
  enable_closedset = true,
  reopen_closedset = false,
  weight = 1,
  maxdepth = typemax(Int64),
  hashfn = nothing,
)
  key = _choosekey(key, hashfn)
  start_time = time()
  end_time = start_time + timeout
  closedsetsize = 0
  opensetsize = 0

  for depth = 0:maxdepth
    depth_first_timeout = max(end_time - time(), 0.0)
    res, cutoff = _depthfirst(
      neighbours,
      start,
      goal,
      cost,
      isgoal,
      key,
      depth_first_timeout,
      depth,
      enable_closedset,
    )
    if res.status in (:success, :timeout)
      return res
    end
    # the closed set contains every state within `depth` steps from the start
    exhausted = !cutoff || (enable_closedset && res.closedsetsize == closedsetsize)
    closedsetsize = res.closedsetsize
    opensetsize = res.opensetsize
    if exhausted
      break
    end
  end
  return UninformedSearchResult(:nopath, [start], zero(Int64), closedsetsize, opensetsize)
end

mutable struct BreadthFirstSearchState{TState, TKey}
  # first in, first out. Removing the first element of a vector doesn't move the others
  openset::Vector{UninformedSearchNode{TState}}
  closedset::Set{TKey}
  start_time::Float64
end

function _breadthfirst!(
  search_state::BreadthFirstSearchState{TState, TKey},
  neighbours,
  start,
  goal,
  cost,
  isgoal,
  key,
  timeout,
  maxdepth,
  enable_closedset,
) where {TState, TKey}
  while !isempty(search_state.openset)
    node = popfirst!(search_state.openset)
    node_data = node.data
    if isgoal(node_data, goal)
      return _uninformedresult(:success, reconstructpath(node), cost, search_state)
    end

    if timeout < Inf && time() - search_state.start_time >= timeout
      return _uninformedresult(:timeout, reconstructpath(node), cost, search_state)
    end

    if enable_closedset
      node_key = key(node_data)
      # the same state can be pushed more than once before being expanded
      node_key in search_state.closedset && continue
      push!(search_state.closedset, node_key)
    end

    for neighbour in neighbours(node_data)
      new_depth = node.depth + 1
      if (enable_closedset && key(neighbour) in search_state.closedset) ||
         new_depth > maxdepth
        continue
      end

      neighbour_node = UninformedSearchNode(neighbour, new_depth, node)
      push!(search_state.openset, neighbour_node)
    end
  end

  return _uninformedresult(:nopath, [start], cost, search_state)
end

"""
Executes a breadth first search given the neighbours function, the start and goal state.
The path found has the minimum number of steps. Use the `maxdepth` parameter to limit the search to
a certain depth.

It takes the same arguments as [`astar`](@ref), but `heuristic`, `maxcost`, `reopen_closedset` and
`weight` have no effect, and `cost` is only used for the cost of the returned path: with
costs that aren't all the same, there could be a cheaper path with more steps.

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
  enable_closedset = true,
  reopen_closedset = false,
  weight = 1,
  maxdepth = typemax(Int64),
  hashfn = nothing,
)
  key = _choosekey(key, hashfn)
  start_time = time()
  start_key = key(start)

  start_node = UninformedSearchNode(start, 0, nothing)
  search_state = BreadthFirstSearchState([start_node], Set{typeof(start_key)}(), start_time)

  return _breadthfirst!(
    search_state,
    neighbours,
    start,
    goal,
    cost,
    isgoal,
    key,
    timeout,
    maxdepth,
    enable_closedset,
  )
end
