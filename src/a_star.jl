import Base

# A state found by the search, with the cost to reach it (`g`) and the estimated total cost (`f`)
struct AStarNode{TState, TCost <: Number}
  data::TState
  g::TCost
  f::TCost
  # index of the predecessor in the vector with all the nodes of the search, 0 for the start
  parent::Int64
end

# Same as the one with a node, for a vector of nodes that refer to their parent by index
function reconstructpath(nodes::AbstractVector, index)
  res = fieldtype(eltype(nodes), :data)[]
  while index != 0
    node = nodes[index]
    push!(res, node.data)
    index = node.parent
  end
  return reverse!(res)
end

# Entry of the open heap. The costs are copied from the node, so that the heap can be ordered
# without looking up the nodes, and so that outdated entries can be recognized: when a cheaper
# path to an open node is found, a new entry is pushed and the old one, that has a higher `g`
# than the node, is skipped once it is popped.
struct OpenEntry{TEstimate <: Number, TCost <: Number}
  f::TEstimate
  g::TCost
  index::Int64
end

# Lower estimated total costs come first. Ties are won by the entry that is further from the
# start, since the remaining part of its cost, the one that is only estimated, is smaller.
function Base.isless(e1::OpenEntry, e2::OpenEntry)
  return isless(e1.f, e2.f) || (isequal(e1.f, e2.f) && isless(e2.g, e1.g))
end

"""
    AStarResult{TState, TCost}

Result of a search, containing the solution path and search statistics. All the search functions
return it, except [`anytime_astar`](@ref).

# Fields
- `status::Symbol`: Search result - `:success`, `:timeout`, or `:nopath`
- `path::Vector{TState}`: Sequence of states from start to goal (or best found)
- `cost::TCost`: Total cost of the path
- `closedsetsize::Int64`: Number of states explored (size of closed set)
- `opensetsize::Int64`: Number of states still to explore when search ended
"""
struct AStarResult{TState, TCost <: Number}
  status::Symbol
  path::Vector{TState}
  cost::TCost
  closedsetsize::Int64
  opensetsize::Int64
end

# Returned by `_astar!` when the costs or heuristics don't fit in the current cost type:
# the search has to be restarted using `TCost` instead
struct WidenCost{TCost <: Number} end

# A path to a state that was already expanded with a more expensive one
struct IgnoredPath{TState, TCost <: Number, TKey}
  data::TState
  key::TKey
  g::TCost
  # index of the previous node
  parent::Int64
end

mutable struct AStarSearchState{TState, TCost <: Number, TKey, TIndex, TNodes}
  # Every node of the search. They are stored inline and refer to each other by index, to
  # avoid an allocation for each node: with millions of them most of the time would be spent
  # in garbage collection. See `_newnodes`
  nodes::TNodes
  # whether each node was already expanded
  closed::BitVector
  # can also contain outdated entries, see `OpenEntry`
  openheap::OpenHeap{OpenEntry{TCost, TCost}}
  # index of the best node for each state, either open or closed, see `_indextype`.
  # The closed ones are only kept if the closed set is enabled
  indexes::TIndex
  # Cheaper paths to closed states, that were ignored because `reopen_closedset` is false. Only
  # stored if there is a `maxcost` or an `upperbound`, see `_reopen!`
  ignored::Vector{IgnoredPath{TState, TCost, TKey}}
  opensetsize::Int64
  closedsetsize::Int64
  start_time::Float64
  best_index::Int64
  best_heuristic::TCost

  function AStarSearchState(
    nodes::TNodes,
    start_node::AStarNode{TState, TCost},
    start_key::TKey,
    start_heuristic::TCost,
    start_time::Float64,
    indexes::TIndex,
  ) where {TState, TCost, TKey, TIndex, TNodes}
    push!(nodes, start_node)
    _, place = _lookup(indexes, nodes, start_key)
    _store!(indexes, nodes, start_key, place, 1)
    return new{TState, TCost, TKey, TIndex, TNodes}(
      nodes,
      falses(1),
      heappush!(
        OpenHeap{OpenEntry{TCost, TCost}}(),
        OpenEntry(start_node.f, start_node.g, 1),
      ),
      indexes,
      IgnoredPath{TState, TCost, TKey}[],
      1,
      0,
      start_time,
      1,
      start_heuristic,
    )
  end
end

function _result(
  astar_state::AStarSearchState{TState, TCost},
  status,
  index,
) where {TState, TCost}
  return AStarResult{TState, TCost}(
    status,
    reconstructpath(astar_state.nodes, index),
    astar_state.nodes[index].g,
    astar_state.closedsetsize,
    astar_state.opensetsize,
  )
end

# If a closed state was reached with an expensive path, the `maxcost` and the `upperbound` can cut
# all the paths that go through it, even if a cheaper one to the same state was found later and ignored. So when there is
# nothing else to expand, and before giving up, the ignored paths are added to the open set.
# Doing it immediately, like with `reopen_closedset`, would often make the search much slower.
# Returns whether there is something to expand
function _reopen!(
  astar_state::AStarSearchState{TState, TCost, TKey},
) where {TState, TCost, TKey}
  nodes = astar_state.nodes
  for path in astar_state.ignored
    knownindex, place = _lookup(astar_state.indexes, nodes, path.key)
    known = nodes[knownindex]
    path.g < known.g || continue
    f = path.g + (known.f - known.g)
    node = AStarNode{TState, TCost}(path.data, path.g, f, path.parent)
    if astar_state.closed[knownindex]
      push!(nodes, node)
      push!(astar_state.closed, false)
      index = length(nodes)
      _store!(astar_state.indexes, nodes, path.key, place, index)
      astar_state.opensetsize += 1
      astar_state.closedsetsize -= 1
    else
      # another ignored path to the same state was already added
      nodes[knownindex] = node
      index = knownindex
    end
    heappush!(astar_state.openheap, OpenEntry{TCost, TCost}(f, path.g, index))
  end
  empty!(astar_state.ignored)
  return !isempty(astar_state.openheap)
end

function _astar!(
  astar_state::AStarSearchState{TState, TCost, TKey},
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
  weight,
  memorylimit = nothing,
) where {TState, TCost <: Number, TKey}
  nodes = astar_state.nodes
  closed = astar_state.closed
  openheap = astar_state.openheap
  indexes = astar_state.indexes

  while !isempty(openheap) || _reopen!(astar_state)
    # only `memory_bounded_astar` has a limit, and a way to continue after it
    if !isnothing(memorylimit) && _isfull(memorylimit, astar_state)
      return _continue!(
        memorylimit,
        astar_state,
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
        weight,
      )
    end

    entry = heappop!(openheap)
    index = entry.index
    node = nodes[index]
    if entry.g != node.g
      # a cheaper path to this node was found after pushing this entry
      continue
    end
    astar_state.opensetsize -= 1

    if isgoal(node.data, goal) && node.g < limits.upperbound
      return _result(astar_state, :success, index)
    end

    if timeout < Inf && time() - astar_state.start_time >= timeout
      return _result(astar_state, :timeout, astar_state.best_index)
    end

    closed[index] = true
    if enable_closedset
      astar_state.closedsetsize += 1
    else
      _delete!(indexes, nodes, key(node.data))
    end

    nodeheuristic = node.f - node.g
    if nodeheuristic < astar_state.best_heuristic
      astar_state.best_heuristic = nodeheuristic
      astar_state.best_index = index
    end

    for neighbour in neighbours(node.data)
      neighbourkey = key(neighbour)
      # 0 if the state is not known
      knownindex, place = _lookup(indexes, nodes, neighbourkey)
      isclosed = knownindex != 0 && closed[knownindex]
      if isclosed && !reopen_closedset && !_islimited(limits)
        continue
      end

      gfromthisnode = node.g + _checkcost(cost(node.data, neighbour), node.data, neighbour)
      GCost = promote_type(TCost, typeof(gfromthisnode))
      if GCost !== TCost
        return WidenCost{GCost}()
      end

      if gfromthisnode > limits.maxcost
        continue
      end

      if knownindex == 0
        estimate = heuristic(neighbour, goal)
        if _isuseless(limits, gfromthisnode, estimate)
          continue
        end
        neighbourheuristic = _applyweight(weight, estimate)
        HCost = promote_type(TCost, typeof(neighbourheuristic))
        if HCost !== TCost
          return WidenCost{HCost}()
        end
      else
        known = nodes[knownindex]
        if gfromthisnode >= known.g
          continue
        end
        if isclosed && !reopen_closedset
          push!(
            astar_state.ignored,
            IgnoredPath{TState, TCost, TKey}(neighbour, neighbourkey, gfromthisnode, index),
          )
          continue
        end
        neighbourheuristic = known.f - known.g
      end

      neighbourf = gfromthisnode + neighbourheuristic
      if isinf(neighbourf)
        # the goal can't be reached from here
        continue
      end
      neighbournode = AStarNode{TState, TCost}(neighbour, gfromthisnode, neighbourf, index)
      if knownindex == 0 || isclosed
        # a closed node can be the parent of others, so it is not updated but replaced
        push!(nodes, neighbournode)
        push!(closed, false)
        neighbourindex = length(nodes)
        _store!(indexes, nodes, neighbourkey, place, neighbourindex)
        astar_state.opensetsize += 1
        astar_state.closedsetsize -= isclosed
      else
        nodes[knownindex] = neighbournode
        neighbourindex = knownindex
      end
      heappush!(
        openheap,
        OpenEntry{TCost, TCost}(neighbourf, gfromthisnode, neighbourindex),
      )
    end
  end

  return _result(astar_state, :nopath, astar_state.best_index)
end

# Run the search with the given cost type, restarting it with a wider one if needed.
# When `cost` and `heuristic` are type stable this can only happen while expanding the start.
# `params` are the other arguments of `_astar!`, in a tuple so that Julia specializes on them.
function _astar_with_cost_type(
  ::Type{TCost},
  start,
  start_key,
  start_heuristic,
  start_time,
  key,
  folder,
  params::Tuple,
) where {TCost <: Number}
  start_node = AStarNode{typeof(start), TCost}(start, zero(TCost), start_heuristic, 0)
  nodes = _newnodes(typeof(start_node), folder)
  res = try
    astar_state = AStarSearchState(
      nodes,
      start_node,
      start_key,
      convert(TCost, start_heuristic),
      start_time,
      _indextype(key, typeof(start_key))(),
    )
    _astar!(astar_state, params...)
  finally
    _close!(nodes)
  end
  if res isa WidenCost
    return _astar_with_cost_type(
      _costtype(res),
      start,
      start_key,
      start_heuristic,
      start_time,
      key,
      folder,
      params,
    )
  end
  return res
end

_costtype(::WidenCost{TCost}) where {TCost} = TCost

"""
  astar(neighbours, start, goal;
        heuristic=defaultheuristic, cost=defaultcost, isgoal=defaultisgoal, key=identity, timeout=Inf, maxcost=Inf, upperbound=Inf, enable_closedset=true, reopen_closedset=false, weight=1, folder=nothing)

Execute the A* algorithm to get the best path from the start state to reach a goal condition.
Only the first 3 arguments are mandatory, all the others are optional.

It returns a structure in which the `status` field is a Symbol that can be either:
- `:success`: the algorithm found a path from start to goal
- `:timeout`: the algorithm timed out, a partial path to the best state is returned in the `path` field
- `:nopath`: the algorithm didn't find any path to a goal, the path to the best state is still returned

The other fields are:
- `path`: an array of states from the start state to the goal or the best found state
- `cost`: the cost of the returned path
- `closedsetsize`: how many states the algorithm tested if they were a goal (size of the closed set)
- `opensetsize`: how many states were still in the open set when the algorithm ended

# Arguments
- `neighbours`: a function that takes a state and returns the neighbour states as an array (or iterable)
- `start`: the starting state, the type of the state is completely unrestricted
- `goal`: the goal state, the type is unrestricted, usually it's the same as the start
- `heuristic`: a function that given a state and the goal returns an estimate of the cost to reach goal, or `Inf` if it can't be reached from that state, that is then ignored. This estimate should be optimistic (never more than the real cost) and consistent (it never decreases by more than the cost of a transition) if you want to be sure to get the best path. If it's optimistic but not consistent, see `reopen_closedset`. Notice that the best path could be very expensive to find: if a good but not guaranteed optimal path is enough, see `weight`
- `cost`: a function that takes the current state and a neighbour and returns the cost to do that state transition. By default all transitions cost 1. An `ArgumentError` is thrown if a cost is negative or `NaN`
- `isgoal`: a function that takes a state and the goal and evaluates if the goal is reached (by default ==)
- `key`: a function that takes a state and returns the key that identifies it: states with equal keys count as the same one. By default it is `identity`, so the keys are the states themselves, like in a `Dict`. Another function can merge equivalent states, like a board and its mirror image: it is only safe if they have the same remaining cost to the goal and equivalent neighbours. Its old name, `hashfn`, is deprecated. *WARNING* if your states are structs with arrays or other mutable fields, define both `==` and `hash(state, h::UInt)` for them, otherwise equal states are never recognized and the search might not end! With `key=hash` only a number is kept for each state: it can be faster with big states, but different states with the same hash are confused, so the result could be wrong
- `timeout`: timeout in number of seconds after which the algorithm stops returning the best partial path to the state with the lowest heuristic, by default it is unrestricted. Please notice that the algorithm will run _AT LEAST_ the specified time.
- `maxcost`: a maximum bound of the accumulated cost of the path, this can result in a :nopath result even if a path to the goal (with a greater cost) exists. By default it is Inf
- `upperbound`: only look for a path that costs less than this, by default Inf. Use it when you already know a path to the goal, for example from a faster algorithm, and pass its cost: `:success` then means that a cheaper path was found, and `:nopath` that there isn't any. Unlike `maxcost`, it also ignores the states where the cost of the path plus the heuristic (without the `weight`) isn't lower than the bound, so fewer states are stored. The heuristic has to be optimistic, otherwise a cheaper path could be missed
- `enable_closedset`: keep track of already visited nodes to avoid visiting them again, you might want to disable this if you know there isn't any loop in the state space graph (by default true)
- `reopen_closedset`: visit again an already visited node when a cheaper path to it is found (by default false). Enable it to be sure to get the best path when the heuristic is optimistic but not consistent. Avoid it with heuristics that overestimate or a `weight` greater than 1: the search could become much slower
- `weight`: multiply the heuristic by this number (by default 1). With a weight greater than 1 the algorithm will usually be much faster, and the cost of the path is at most `weight` times the best one, if the heuristic is optimistic and consistent. If the weight isn't an integer the cost is a floating point number
- `folder`: a folder where to store the states instead of keeping them all in memory, by default `nothing`. Use it when the search doesn't fit in memory, with a folder on a fast disk such as an SSD. The operating system still keeps the states used recently in the free memory, so a search that would fit is about as fast as without it. What recognizes the known states and the open set stay in memory. The states and the costs must have a fixed size (`isbitstype` is true for their types), such as numbers, tuples and structs of them. The file is deleted when the search ends, and an error is thrown if the disk is full

# References
- Hart, P. E., Nilsson, N. J. and Raphael, B. (1968). [A Formal Basis for the Heuristic Determination of Minimum Cost Paths](https://doi.org/10.1109/TSSC.1968.300136). IEEE Transactions on Systems Science and Cybernetics 4(2), 100-107
- Pohl, I. (1970). [Heuristic search viewed as path finding in a graph](https://doi.org/10.1016/0004-3702%2870%2990007-X). Artificial Intelligence 1(3-4), 193-204
- Likhachev, M., Gordon, G. and Thrun, S. (2003). [ARA\\*: Anytime A\\* with Provable Bounds on Sub-Optimality](https://proceedings.neurips.cc/paper/2003/hash/ee8fe9093fbbb687bef15a38facc44d2-Abstract.html). Advances in Neural Information Processing Systems 16, 767-774
"""
function astar(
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
  folder = nothing,
  hashfn = nothing,
)
  key = _choosekey(key, hashfn)
  start_time = time()
  limits = CostLimits(maxcost, upperbound)
  heuristicweight = _checkweight(weight)
  checkedheuristic = _checked(heuristic)
  start_heuristic = _applyweight(heuristicweight, checkedheuristic(start, goal))

  return _astar_with_cost_type(
    typeof(start_heuristic),
    start,
    key(start),
    start_heuristic,
    start_time,
    key,
    folder,
    (
      neighbours,
      goal,
      checkedheuristic,
      cost,
      isgoal,
      key,
      timeout,
      limits,
      enable_closedset,
      reopen_closedset,
      heuristicweight,
    ),
  )
end
