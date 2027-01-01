"""
    AnytimeAStarResult{TState, TCost}

Result of an anytime A* search. It has the same fields as [`AStarResult`](@ref), and `bound`.

# Fields
- `status::Symbol`: Search result - `:success`, `:timeout`, or `:nopath`
- `path::Vector{TState}`: Sequence of states from start to goal (or best found)
- `cost::TCost`: Total cost of the path
- `closedsetsize::Int64`: How many times a state was expanded
- `opensetsize::Int64`: Number of states that could still lead to a better path when search ended
- `bound::Float64`: The cost of the path is at most `bound` times the best one: 1 means that no better path exists. Infinite if the goal wasn't reached
"""
struct AnytimeAStarResult{TState, TCost <: Number}
  status::Symbol
  path::Vector{TState}
  cost::TCost
  closedsetsize::Int64
  opensetsize::Int64
  bound::Float64
end

struct AnytimeAStarNode{TState, TCost <: Number}
  data::TState
  g::TCost
  h::TCost
  # index of the predecessor, 0 for the start
  parent::Int64
end

# What happened to a node. The nodes that were expanded have instead the number of the round in
# which they were
const OPEN = 0
# a cheaper path was found to a state already expanded in this round: wait for the next one
const POSTPONED = -1

mutable struct AnytimeAStarSearchState{TState, TCost <: Number, TKey}
  # Every node of the search, like in `astar`. The ones that were expanded never change, because
  # they are the parents of others: a cheaper path to them creates a new node
  nodes::Vector{AnytimeAStarNode{TState, TCost}}
  # `OPEN`, `POSTPONED` or the round in which each node was expanded
  rounds::Vector{Int32}
  # ordered by g + weight * h, it can also contain outdated entries
  openheap::OpenHeap{OpenEntry{Float64, TCost}}
  # index of the best node for each state
  indexes::Dict{TKey, Int64}
  round::Int64
  expanded::Int64
  start_time::Float64
  best_index::Int64
  # index of the best goal found, 0 if there isn't any
  goal_index::Int64
end

# Whether going through a node could improve the best path to the goal found so far
function _canimprove(search_state::AnytimeAStarSearchState, g, h)
  goal_index = search_state.goal_index
  return goal_index == 0 || g + h < search_state.nodes[goal_index].g
end

# The nodes to expand to find a better path
function _candidates(search_state::AnytimeAStarSearchState)
  return findall(eachindex(search_state.nodes)) do index
    node = search_state.nodes[index]
    return search_state.rounds[index] <= 0 && _canimprove(search_state, node.g, node.h)
  end
end

# How far from the best cost the best path found can be. The best path goes through at least one
# of the candidates, so its cost can't be lower than their lowest g + h
function _bound(search_state::AnytimeAStarSearchState, candidates)
  search_state.goal_index == 0 && return Inf
  isempty(candidates) && return 1.0
  nodes = search_state.nodes
  lowest = minimum(index -> nodes[index].g + nodes[index].h, candidates)
  return Float64(nodes[search_state.goal_index].g / lowest)
end

function _result(
  search_state::AnytimeAStarSearchState{TState, TCost},
  status,
  candidates,
) where {TState, TCost}
  found = search_state.goal_index != 0
  index = found ? search_state.goal_index : search_state.best_index
  return AnytimeAStarResult{TState, TCost}(
    found ? :success : status,
    reconstructpath(search_state.nodes, index),
    search_state.nodes[index].g,
    search_state.expanded,
    length(candidates),
    _bound(search_state, candidates),
  )
end

# Weighted A* on the nodes in the open heap, expanding each state at most once.
# Returns whether the time is over, or the wider cost type that is needed
function _anytime_round!(
  search_state::AnytimeAStarSearchState{TState, TCost, TKey},
  weight,
  neighbours,
  goal,
  heuristic,
  cost,
  isgoal,
  key,
  timeout,
  limits,
  enable_closedset,
  reopen_closedset,
) where {TState, TCost <: Number, TKey}
  nodes = search_state.nodes
  rounds = search_state.rounds
  openheap = search_state.openheap
  indexes = search_state.indexes

  while !isempty(openheap)
    entry = heappop!(openheap)
    index = entry.index
    node = nodes[index]
    if entry.g != node.g || !_canimprove(search_state, node.g, node.h)
      continue
    end

    if search_state.goal_index != 0 &&
       weight > 1 &&
       entry.f >= nodes[search_state.goal_index].g
      # the best path found is already good enough for this weight
      return false
    end

    if isgoal(node.data, goal) && node.g < limits.upperbound
      search_state.goal_index = index
      rounds[index] = search_state.round
      return false
    end

    if timeout < Inf && time() - search_state.start_time >= timeout
      return true
    end

    rounds[index] = search_state.round
    search_state.expanded += 1
    if !enable_closedset
      delete!(indexes, key(node.data))
    end

    if node.h < nodes[search_state.best_index].h
      search_state.best_index = index
    end

    for neighbour in neighbours(node.data)
      neighbourkey = key(neighbour)
      # 0 if the state is not known
      knownindex = get(indexes, neighbourkey, 0)

      g = node.g + _checkcost(cost(node.data, neighbour), node.data, neighbour)
      GCost = promote_type(TCost, typeof(g))
      if GCost !== TCost
        return WidenCost{GCost}()
      end

      if g > limits.maxcost
        continue
      end

      if knownindex == 0
        h = heuristic(neighbour, goal)
        if _isuseless(limits, g, h)
          continue
        end
        HCost = promote_type(TCost, typeof(h))
        if HCost !== TCost
          return WidenCost{HCost}()
        end
      else
        known = nodes[knownindex]
        if g >= known.g
          continue
        end
        h = known.h
      end

      if isinf(g + h)
        # the goal can't be reached from here
        continue
      end

      if !_canimprove(search_state, g, h)
        continue
      end

      neighbournode = AnytimeAStarNode{TState, TCost}(neighbour, g, h, index)
      if knownindex == 0 || rounds[knownindex] > 0
        postpone =
          knownindex != 0 && rounds[knownindex] == search_state.round && !reopen_closedset
        push!(nodes, neighbournode)
        push!(rounds, postpone ? POSTPONED : OPEN)
        neighbourindex = length(nodes)
        indexes[neighbourkey] = neighbourindex
      else
        nodes[knownindex] = neighbournode
        neighbourindex = knownindex
      end
      if rounds[neighbourindex] == OPEN
        f = Float64(g + weight * h)
        heappush!(openheap, OpenEntry{Float64, TCost}(f, g, neighbourindex))
      end
    end
  end

  return false
end

# Put the candidates in the open heap, ordered for the given weight
function _startround!(
  search_state::AnytimeAStarSearchState{TState, TCost},
  candidates,
  weight,
) where {TState, TCost}
  nodes = search_state.nodes
  search_state.round += 1
  search_state.rounds[candidates] .= OPEN
  resize!(search_state.openheap.entries, length(candidates))
  map!(search_state.openheap.entries, candidates) do index
    node = nodes[index]
    f = Float64(node.g + weight * node.h)
    return OpenEntry{Float64, TCost}(f, node.g, index)
  end
  heapify!(search_state.openheap)
  return nothing
end

# Run the search with the given cost type, restarting it with a wider one if needed, like
# `_astar_with_cost_type`. `params` are the last arguments of `_anytime_round!`
function _anytime_astar_with_cost_type(
  ::Type{TCost},
  start,
  start_key,
  start_heuristic,
  start_time,
  weight::Float64,
  params::Tuple,
) where {TCost <: Number}
  TState = typeof(start)
  search_state = AnytimeAStarSearchState{TState, TCost, typeof(start_key)}(
    [AnytimeAStarNode{TState, TCost}(start, zero(TCost), start_heuristic, 0)],
    Int32[OPEN],
    OpenHeap{OpenEntry{Float64, TCost}}(),
    Dict(start_key => 1),
    0,
    0,
    start_time,
    1,
    0,
  )
  roundweight = weight

  while true
    candidates = _candidates(search_state)
    if isempty(candidates)
      return _result(search_state, :nopath, candidates)
    end

    # Halve the distance from the best cost at each round, down to 1. The new weight is always
    # lower than the bound, so at least one of the candidates will be expanded
    roundweight = min(roundweight, (1 + _bound(search_state, candidates)) / 2)
    if roundweight < 1.02
      roundweight = 1.0
    end
    _startround!(search_state, candidates, roundweight)

    res = _anytime_round!(search_state, roundweight, params...)
    if res isa WidenCost
      return _anytime_astar_with_cost_type(
        _costtype(res),
        start,
        start_key,
        start_heuristic,
        start_time,
        weight,
        params,
      )
    elseif res
      return _result(search_state, :timeout, _candidates(search_state))
    end
  end
end

"""
  anytime_astar(neighbours, start, goal;
                heuristic=defaultheuristic, cost=defaultcost, isgoal=defaultisgoal, key=identity, timeout=Inf, maxcost=Inf, upperbound=Inf, enable_closedset=true, reopen_closedset=false, weight=3)

Execute an anytime A* algorithm: it quickly finds a path from the start state to reach a goal condition, then it keeps improving it until it is the best one or the `timeout` is over.
Use it instead of `astar` when the time is limited and a path that isn't the best is still useful: `astar` only finds a path to the goal when its search is complete.
Without a `timeout` it finds paths with the same cost as `astar`, in a similar time or up to a few times slower.

It starts as `astar` with the given `weight`, then it repeats the search with lower and lower weights, without expanding again the states whose path didn't change (it is based on the ARA* algorithm).

It returns the same fields as `astar`, with these differences:
- `status`: it is `:success` every time a path to the goal was found, even if the `timeout` ended the search before being sure that it is the best one
- `bound`: the cost of the path is at most `bound` times the best one. It is 1 if no better path exists, and `Inf` if the goal wasn't reached
- `closedsetsize`: how many times a state was expanded. The same state can be counted more than once
- `opensetsize`: how many states could still lead to a better path when the search ended

# Arguments
The arguments are the same as `astar`, except for:
- `heuristic`: `bound` is only right if the heuristic is optimistic (never more than the real cost). It doesn't have to be consistent, even if `reopen_closedset` is false
- `weight`: the one of the first search, at least 1. With a higher one the first path is usually found sooner, but it is more expensive
- `reopen_closedset`: when a cheaper path to an already visited node is found, visit it again immediately, instead of waiting for the search with the next weight (by default false). The final path has the same cost in both cases

# References
- Likhachev, M., Gordon, G. and Thrun, S. (2003). [ARA\\*: Anytime A\\* with Provable Bounds on Sub-Optimality](https://proceedings.neurips.cc/paper/2003/hash/ee8fe9093fbbb687bef15a38facc44d2-Abstract.html). Advances in Neural Information Processing Systems 16, 767-774
- Hansen, E. A. and Zhou, R. (2007). [Anytime Heuristic Search](https://doi.org/10.1613/jair.2096). Journal of Artificial Intelligence Research 28, 267-297
"""
function anytime_astar(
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
  weight = 3,
  hashfn = nothing,
)
  key = _choosekey(key, hashfn)
  if !(1 <= weight < Inf)
    throw(ArgumentError("the weight has to be at least 1 and finite, got $weight"))
  end
  start_time = _starttime(timeout)
  # the weight is applied later, because it changes
  checkedheuristic = _checked(heuristic)
  start_heuristic = checkedheuristic(start, goal)

  return _anytime_astar_with_cost_type(
    typeof(start_heuristic),
    start,
    key(start),
    start_heuristic,
    start_time,
    Float64(weight),
    (
      neighbours,
      goal,
      checkedheuristic,
      cost,
      isgoal,
      key,
      timeout,
      CostLimits(maxcost, upperbound),
      enable_closedset,
      reopen_closedset,
    ),
  )
end
