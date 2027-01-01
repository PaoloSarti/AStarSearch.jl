# Two searches, one from the start and one from the goal, that meet somewhere in the middle.
#
# The first state where they meet isn't always on the best path, so they go on until no better path
# can exist. How soon that is depends on the order in which the states are expanded:
#
# - With consistent heuristics the order is by 2g + h - hother, where h is the estimated cost to
#   reach the end of the search and hother the one from its beginning. It is the same as running
#   Dijkstra's algorithm from both sides, after replacing the cost of a transition from a to b with
#   cost(a, b) + p(b) - p(a), where p = (h - hother) / 2 (Ikeda et al., 1994). BAE* and DIBBS use
#   the same order, and the same condition to end the search. These costs are never negative, so a
#   state is expanded only when its best path is known, and a path that wasn't found yet costs at
#   least half of the sum of the first priorities of the two searches.
# - That isn't true if the heuristic is inconsistent or multiplied by a weight. Then each side is a
#   normal A*, ordered by g + h, and the search ends when one of them would end by itself.
#
# If the `key` merges equivalent states, like a board and its mirror image, the searches can meet in
# two different ones. Then the path continues from the state of the forward search, with the
# neighbours that have the same keys as the states of the backward one. But `heuristic(start, state)`
# can't be used: the mirror image of the state could be nearer to the start. So the first time that
# two different states have the same key the search restarts without it. Until then nothing was
# merged, so if it never happens the result is the same as with a `key` that doesn't merge states.

struct BidirectionalNode{TState, TCost <: Number, TPriority <: Number}
  data::TState
  g::TCost
  h::TCost
  # what to add to g, or to 2g, to get the priority
  offset::TPriority
  # index of the previous node in the same side of the search, 0 for the first one
  parent::Int64
end

# One of the two searches. The nodes are stored like in `astar`
struct SearchSide{TState, TCost <: Number, TPriority <: Number, TKey}
  nodes::Vector{BidirectionalNode{TState, TCost, TPriority}}
  closed::BitVector
  openheap::OpenHeap{OpenEntry{TPriority, TCost}}
  indexes::Dict{TKey, Int64}
  # cheaper paths to closed states, like in `astar`
  ignored::Vector{IgnoredPath{TState, TCost, TKey}}
end

# The functions of the problem, as seen from one of the two sides
struct SideFunctions{TNext, TCostFunction, THeuristic, TOther, TWeight}
  # the states that can be reached with a step
  next::TNext
  # cost of that step
  cost::TCostFunction
  # estimated cost to reach the end of this search, and from its beginning, without the weight
  heuristic::THeuristic
  otherheuristic::TOther
  weight::TWeight
end

# Returned when two different states have the same key, to restart the search
struct MergedStates end

# How to find out if two states with the same key were merged. With `identity` they are never
# different, so there is no need to compare them
_differ(::typeof(identity)) = (a, b) -> false
_differ(key) = !=

mutable struct BidirectionalSearchState{TState, TCost <: Number, TPriority <: Number, TKey}
  const forward::SearchSide{TState, TCost, TPriority, TKey}
  const backward::SearchSide{TState, TCost, TPriority, TKey}
  const consistent::Bool
  opensetsize::Int64
  closedsetsize::Int64
  # node with the lowest heuristic expanded by the forward search
  best_index::Int64
  # the best path found goes through these two nodes, that have the same state. 0 if there isn't any
  forward_meeting::Int64
  backward_meeting::Int64
  # cost of that path
  best_cost::TCost
end

# Small integers would overflow, because the priorities are up to twice the costs
_prioritytype(::Type{TCost}) where {TCost} = promote_type(TCost, Int64)

function _priority(search_state::BidirectionalSearchState, node::BidirectionalNode)
  g = convert(typeof(node.offset), node.g)
  return search_state.consistent ? g + g + node.offset : g + node.offset
end

function _offset(
  search_state::BidirectionalSearchState{TState, TCost, TPriority},
  functions,
  state,
  h,
) where {TState, TCost, TPriority}
  offset = convert(TPriority, h)
  search_state.consistent || return offset
  return offset -
         convert(TPriority, _applyweight(functions.weight, functions.otherheuristic(state)))
end

_found(search_state::BidirectionalSearchState) = search_state.forward_meeting != 0

# Whether a path that goes through a state could be better than the best one found
function _canimprove(search_state::BidirectionalSearchState, g, h)
  return !_found(search_state) || g + h < search_state.best_cost
end

function _pushnode!(
  search_state::BidirectionalSearchState,
  side::SearchSide{TState, TCost, TPriority},
  index,
) where {TState, TCost, TPriority}
  node = side.nodes[index]
  priority = _priority(search_state, node)
  heappush!(side.openheap, OpenEntry{TPriority, TCost}(priority, node.g, index))
  return nothing
end

# If the other side knows the state of a new node too, there is a path that goes through it.
# Returns whether they are two different states with the same key
function _meet!(
  search_state::BidirectionalSearchState,
  side::SearchSide,
  other::SearchSide,
  index,
  statekey,
  limits,
  differ,
)
  otherindex = get(other.indexes, statekey, 0)
  otherindex == 0 && return false
  node = side.nodes[index]
  othernode = other.nodes[otherindex]
  total = node.g + othernode.g
  if !_isover(limits, total) && (!_found(search_state) || total < search_state.best_cost)
    differ(node.data, othernode.data) && return true
    isforward = side === search_state.forward
    search_state.best_cost = total
    search_state.forward_meeting = isforward ? index : otherindex
    search_state.backward_meeting = isforward ? otherindex : index
  end
  return false
end

# Remove the first entries of the heap, as long as they are useless
function _clean!(search_state::BidirectionalSearchState, side::SearchSide)
  while !isempty(side.openheap)
    entry = heapfirst(side.openheap)
    node = side.nodes[entry.index]
    if entry.g == node.g
      # without the consistency the search ends as soon as this happens, see `_isover`
      if !search_state.consistent || _canimprove(search_state, node.g, node.h)
        return nothing
      end
      search_state.opensetsize -= 1
    end
    heappop!(side.openheap)
  end
  return nothing
end

# Same as the one of `astar`, for one of the two sides
function _reopen!(
  search_state::BidirectionalSearchState,
  side::SearchSide{TState, TCost, TPriority},
) where {TState, TCost, TPriority}
  nodes = side.nodes
  for path in side.ignored
    knownindex = side.indexes[path.key]
    known = nodes[knownindex]
    path.g < known.g || continue
    node = BidirectionalNode{TState, TCost, TPriority}(
      path.data,
      path.g,
      known.h,
      known.offset,
      path.parent,
    )
    if side.closed[knownindex]
      push!(nodes, node)
      push!(side.closed, false)
      index = length(nodes)
      side.indexes[path.key] = index
      search_state.opensetsize += 1
      search_state.closedsetsize -= 1
    else
      # another ignored path to the same state was already added
      nodes[knownindex] = node
      index = knownindex
    end
    _pushnode!(search_state, side, index)
  end
  empty!(side.ignored)
  return nothing
end

# Whether the best path found can't be improved or, if there isn't any, whether no path can cost less
# than the upper bound
function _isover(
  search_state::BidirectionalSearchState{TState, TCost, TPriority},
  limits::CostLimits,
) where {TState, TCost, TPriority}
  if !_found(search_state)
    # Without the consistency there is nothing to check: the states that can't lead to a cheaper path
    # were never added
    search_state.consistent && limits.upperbound < Inf || return false
    total =
      heapfirst(search_state.forward.openheap).f +
      heapfirst(search_state.backward.openheap).f
    # half of the sum, rounded up if the costs are integers. Doubling the bound could overflow
    lowest = TPriority <: Integer ? fld(total + 1, 2) : total / 2
    return lowest >= limits.upperbound
  end
  forward = heapfirst(search_state.forward.openheap).f
  backward = heapfirst(search_state.backward.openheap).f
  best_cost = convert(TPriority, search_state.best_cost)
  if search_state.consistent
    # a better path costs at least 1 less if the costs are integers
    improvement = TPriority <: Integer ? 1 : 0
    return forward + backward + improvement >= best_cost + best_cost
  end
  return forward >= best_cost || backward >= best_cost
end

# Expand the first state of a side. Returns the wider cost type if it's needed, or `MergedStates`
function _expand!(
  search_state::BidirectionalSearchState{TState, TCost, TPriority, TKey},
  side::SearchSide{TState, TCost, TPriority, TKey},
  other::SearchSide{TState, TCost, TPriority, TKey},
  functions::SideFunctions,
  key,
  limits,
  differ,
  enable_closedset,
  reopen_closedset,
) where {TState, TCost <: Number, TPriority <: Number, TKey}
  nodes = side.nodes
  closed = side.closed
  indexes = side.indexes

  index = heappop!(side.openheap).index
  node = nodes[index]
  search_state.opensetsize -= 1
  closed[index] = true
  search_state.closedsetsize += 1
  if !enable_closedset
    delete!(indexes, key(node.data))
  end

  if side === search_state.forward && node.h < nodes[search_state.best_index].h
    search_state.best_index = index
  end

  if search_state.consistent && enable_closedset
    otherindex = get(other.indexes, key(node.data), 0)
    if otherindex != 0 && other.closed[otherindex]
      differ(node.data, other.nodes[otherindex].data) && return MergedStates()
      # both sides know their best path to this state, so the best one through it was found
      return nothing
    end
  end

  for neighbour in functions.next(node.data)
    neighbourkey = key(neighbour)
    # 0 if the state is not known
    knownindex = get(indexes, neighbourkey, 0)
    if knownindex != 0 && differ(neighbour, nodes[knownindex].data)
      return MergedStates()
    end
    isclosed = knownindex != 0 && closed[knownindex]
    if isclosed && !reopen_closedset && !_islimited(limits)
      continue
    end

    g = node.g + functions.cost(node.data, neighbour)
    GCost = promote_type(TCost, typeof(g))
    if GCost !== TCost
      return WidenCost{GCost}()
    end

    if g > limits.maxcost
      continue
    end

    if knownindex == 0
      estimate = functions.heuristic(neighbour)
      if _isuseless(limits, g, estimate)
        continue
      end
      h = _applyweight(functions.weight, estimate)
      HCost = promote_type(TCost, typeof(h))
      if HCost !== TCost
        return WidenCost{HCost}()
      end
      # the end of this search can't be reached from here
      isfinite(h) || continue
      offset = _offset(search_state, functions, neighbour, h)
      isfinite(offset) || continue
    else
      known = nodes[knownindex]
      if g >= known.g
        continue
      end
      if isclosed && !reopen_closedset
        push!(
          side.ignored,
          IgnoredPath{TState, TCost, TKey}(neighbour, neighbourkey, g, index),
        )
        continue
      end
      h = known.h
      offset = known.offset
    end

    if !_canimprove(search_state, g, h)
      continue
    end

    neighbournode =
      BidirectionalNode{TState, TCost, TPriority}(neighbour, g, h, offset, index)
    if knownindex == 0 || isclosed
      # a closed node can be the parent of others, so it is not updated but replaced
      push!(nodes, neighbournode)
      push!(closed, false)
      neighbourindex = length(nodes)
      indexes[neighbourkey] = neighbourindex
      search_state.opensetsize += 1
      search_state.closedsetsize -= isclosed
    else
      nodes[knownindex] = neighbournode
      neighbourindex = knownindex
    end
    _pushnode!(search_state, side, neighbourindex)
    if _meet!(search_state, side, other, neighbourindex, neighbourkey, limits, differ)
      return MergedStates()
    end
  end

  return nothing
end

# Continue the path with the neighbour that has the same key as `state`, that is `state` itself if the
# `key` doesn't merge different ones. Returns the cost of the move
function _continuepath!(path, state, functions, key)
  statekey = key(state)
  previous = path[end]
  bestcost = nothing
  for neighbour in functions.next(previous)
    isequal(key(neighbour), statekey) || continue
    # there can be more than one, with different costs
    stepcost = functions.cost(previous, neighbour)
    if isnothing(bestcost)
      push!(path, neighbour)
      bestcost = stepcost
    elseif stepcost < bestcost
      path[end] = neighbour
      bestcost = stepcost
    end
  end
  if isnothing(bestcost)
    throw(
      ArgumentError(
        "$previous should have $state as a neighbour, or another state with the same `key`. If a move can't be undone, `predecessors` has to be different from `neighbours`. If more states have the same `key`, they must be equivalent",
      ),
    )
  end
  return bestcost
end

function _result(
  search_state::BidirectionalSearchState{TState, TCost},
  status,
  functions,
  key,
) where {TState, TCost}
  forward = search_state.forward.nodes
  if _found(search_state)
    path = reconstructpath(forward, search_state.forward_meeting)
    # the nodes of the other side refer to the next ones in the path
    backward = search_state.backward.nodes
    index = backward[search_state.backward_meeting].parent
    cost = forward[search_state.forward_meeting].g
    while index != 0
      cost += convert(TCost, _continuepath!(path, backward[index].data, functions, key))
      index = backward[index].parent
    end
    goal = backward[1].data
    if path[end] != goal
      throw(
        ArgumentError(
          "$(path[end]) and the goal $goal have the same `key`, but they are different states",
        ),
      )
    end
  else
    path = reconstructpath(forward, search_state.best_index)
    cost = forward[search_state.best_index].g
  end
  return AStarResult{TState, TCost}(
    status,
    path,
    cost,
    search_state.closedsetsize,
    search_state.opensetsize,
  )
end

# `params` are the last arguments of `_expand!`, in a tuple so that Julia specializes on them.
# Without it, each call of `_expand!` would be dispatched at runtime
function _bidirectional_astar!(
  search_state::BidirectionalSearchState,
  forward::SideFunctions,
  backward::SideFunctions,
  start_time,
  timeout,
  params::Tuple,
)
  forward_side = search_state.forward
  backward_side = search_state.backward

  while true
    _clean!(search_state, forward_side)
    _clean!(search_state, backward_side)
    if !_found(search_state)
      isempty(forward_side.openheap) && _reopen!(search_state, forward_side)
      isempty(backward_side.openheap) && _reopen!(search_state, backward_side)
    end
    # when one of the sides has nothing left, every path was found
    if isempty(forward_side.openheap) || isempty(backward_side.openheap)
      return _result(
        search_state,
        _found(search_state) ? :success : :nopath,
        forward,
        params[1],
      )
    end

    if _isover(search_state, params[2])
      return _result(
        search_state,
        _found(search_state) ? :success : :nopath,
        forward,
        params[1],
      )
    end

    if timeout < Inf && time() - start_time >= timeout
      return _result(search_state, :timeout, forward, params[1])
    end

    # The side that generated fewer states is the cheapest one to continue. Comparing the open
    # ones could always choose the same side, and never find out that the other one has ended
    res =
      length(forward_side.nodes) <= length(backward_side.nodes) ?
      _expand!(search_state, forward_side, backward_side, forward, params...) :
      _expand!(search_state, backward_side, forward_side, backward, params...)
    if !isnothing(res)
      return res
    end
  end
end

# A search that only knows its first state
function _searchside(
  ::Type{TCost},
  state::TState,
  statekey::TKey,
  h,
) where {TCost, TState, TKey}
  TPriority = _prioritytype(TCost)
  return SearchSide{TState, TCost, TPriority, TKey}(
    [BidirectionalNode{TState, TCost, TPriority}(state, zero(TCost), h, h, 0)],
    falses(1),
    OpenHeap{OpenEntry{TPriority, TCost}}(),
    Dict(statekey => 1),
    IgnoredPath{TState, TCost, TKey}[],
  )
end

# Run the search with the given cost type, restarting it with a wider one if needed, like
# `_astar_with_cost_type`. `params` are the last arguments of `_expand!`
function _bidirectional_astar_with_cost_type(
  ::Type{TCost},
  start::TState,
  goal::TState,
  keypair::Tuple{TKey, TKey},
  heuristics,
  consistent,
  forward,
  backward,
  start_time,
  timeout,
  params::Tuple,
) where {TCost <: Number, TState, TKey}
  key, limits, differ = params
  search_state = BidirectionalSearchState{TState, TCost, _prioritytype(TCost), TKey}(
    _searchside(TCost, start, keypair[1], heuristics[1]),
    _searchside(TCost, goal, keypair[2], heuristics[2]),
    consistent,
    2,
    0,
    1,
    0,
    0,
    zero(TCost),
  )
  _pushnode!(search_state, search_state.forward, 1)
  _pushnode!(search_state, search_state.backward, 1)
  if _meet!(
    search_state,
    search_state.forward,
    search_state.backward,
    1,
    keypair[1],
    limits,
    differ,
  )
    return MergedStates()
  end

  res = _bidirectional_astar!(search_state, forward, backward, start_time, timeout, params)
  if res isa WidenCost
    return _bidirectional_astar_with_cost_type(
      _costtype(res),
      start,
      goal,
      keypair,
      heuristics,
      consistent,
      forward,
      backward,
      start_time,
      timeout,
      params,
    )
  end
  return res
end

"""
  bidirectional_astar(neighbours, start, goal;
                      heuristic=defaultheuristic, cost=defaultcost, isgoal=defaultisgoal, key=identity, timeout=Inf, maxcost=Inf, upperbound=Inf, enable_closedset=true, reopen_closedset=false, weight=1, predecessors=neighbours)

Execute a bidirectional A* algorithm: one search goes from the start towards the goal, another one from the goal towards the start, until they meet and no better path can exist.
It finds paths with the same cost as `astar`. It usually expands far fewer states when the heuristic is weak or missing, while with a strong one `astar` can be faster.

It returns the same structure as `astar`, with these differences:
- `status`: when it is `:timeout` the path can already reach the goal, but it isn't sure that it is the best one
- `closedsetsize` and `opensetsize` are the sums of the ones of the two searches

# Arguments
The arguments are the same as `astar`, except for:
- `goal`: it has to be a state, of the same type as `start`, because the second search begins from it
- `isgoal`: it can only be `==`, like the default, because it can't tell where the second search should begin. Use `astar` if the goal is a condition
- `predecessors`: a function that takes a state and returns the ones that have it as a neighbour. By default it is the same as `neighbours`, that is right when every move can be undone. *WARNING* if some moves can't be undone and this is missing, or it doesn't return all the predecessors, the result can be `:nopath` even if there is a path, or the path might not be the best one. An `ArgumentError` is thrown if the path has a move that isn't allowed by `neighbours`
- `heuristic`: the search from the goal calls it as `heuristic(start, state)`, to estimate the cost from the start to a state. So both its arguments can change, and it should be optimistic and consistent for both. If it only works for one goal, and ignores its second argument, `heuristic(start, start)` isn't 0: in this case the second search only uses `heuristic(state, goal)`, and the path is still the best one
- `cost`: it is always called in the direction of the real move, also by the search from the goal
- `key`: it can merge equivalent states, like in `astar`, but the moves that arrive in them must be equivalent too, not only the ones that leave from them. It is always true for a symmetry, like a mirror image. The first time that two different states have the same key the search restarts, and from then on it doesn't call `heuristic(start, state)`, that could be wrong for the equivalent ones. An `ArgumentError` is thrown if the path can't be completed because the merged states aren't equivalent
- `upperbound`: the heuristic has to be consistent too, not only optimistic, unless `reopen_closedset` is true
- `reopen_closedset` and `weight`: they give the same guarantees as in `astar`, but if `reopen_closedset` is true or the `weight` is greater than 1 the search ends later, and it's often slower than `astar`

# References
- Sadhukhan, S. K. (2013). Bidirectional heuristic search based on error estimate. CSI Journal of Computing 2(1-2), S1:57-S1:64
- Sewell, E. C. and Jacobson, S. H. (2021). [Dynamically improved bounds bidirectional search](https://doi.org/10.1016/j.artint.2020.103405). Artificial Intelligence 291, 103405
- Ikeda, T. et al. (1994). [A fast algorithm for finding better routes by AI search techniques](https://doi.org/10.1109/VNIS.1994.396824). Vehicle Navigation and Information Systems Conference, 291-296
- Kwa, J. B. H. (1989). [BS\\*: An admissible bidirectional staged heuristic search algorithm](https://doi.org/10.1016/0004-3702%2889%2990069-6). Artificial Intelligence 38(1), 95-109
"""
function bidirectional_astar(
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
  predecessors = neighbours,
  hashfn = nothing,
)
  if isgoal !== defaultisgoal && isgoal !== ==
    throw(
      ArgumentError(
        "bidirectional_astar searches backwards from the `goal` state, so it can't use a custom `isgoal`. Use `astar` instead",
      ),
    )
  end
  start_time = _starttime(timeout)
  # with other names, because assigning a variable used by the functions below makes them slow
  statekey = _choosekey(key, hashfn)
  goalstate = convert(typeof(start), goal)
  consistent = weight <= 1 && !reopen_closedset

  limits = CostLimits(maxcost, upperbound)
  heuristicweight = _checkweight(weight)
  toend = _checked(heuristic)
  start_heuristic = toend(start, goalstate)
  forward_heuristic(state) = toend(state, goalstate)

  function solve(onlytoend, differ)
    function backward_heuristic(state)
      onlytoend || return toend(start, state)
      # from the start to a state, a consistent heuristic can't decrease more than the cost
      h = toend(state, goalstate)
      return consistent && h < start_heuristic ? start_heuristic - h : zero(h)
    end

    heuristics = promote(
      _applyweight(heuristicweight, start_heuristic),
      _applyweight(heuristicweight, backward_heuristic(goalstate)),
    )
    return _bidirectional_astar_with_cost_type(
      eltype(heuristics),
      start,
      goalstate,
      (statekey(start), statekey(goalstate)),
      heuristics,
      consistent,
      SideFunctions(
        neighbours,
        (state, neighbour) -> _checkcost(cost(state, neighbour), state, neighbour),
        forward_heuristic,
        backward_heuristic,
        heuristicweight,
      ),
      SideFunctions(
        predecessors,
        (state, previous) -> _checkcost(cost(previous, state), previous, state),
        backward_heuristic,
        forward_heuristic,
        heuristicweight,
      ),
      start_time,
      timeout,
      (statekey, limits, differ, enable_closedset, reopen_closedset),
    )
  end

  # an optimistic estimate from a state to itself can only be 0
  ignoresgoal = heuristic(start, start) > 0
  res = ignoresgoal ? solve(true, _differ(identity)) : solve(false, _differ(statekey))
  return res isa MergedStates ? solve(true, _differ(identity)) : res
end
