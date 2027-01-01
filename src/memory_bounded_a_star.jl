# A* until it has stored a given number of states, then a depth first search like the one of IDA*
# from each of the states that are still open (A*+IDA*, Bu and Korf, 2019).
#
# The second part never stores new states. It works in rounds, each one with a limit:
#
# - The open states with an estimated total cost up to the limit are taken from the heap. A depth
#   first search visits everything below them up to the limit, then they go back in the heap with
#   the lowest estimated total cost that was over it. They leave the heap if there isn't any.
# - A visit ends early at the states already stored by A* with a path that isn't more expensive,
#   because their own search covers it, and at the ones already visited in the same round with a path
#   that isn't more expensive. The latter are in a table of a fixed size. The paper has neither of
#   these checks.
#
# The heap gives the order of the paper: among the same estimated total costs, the states with the
# lowest heuristic come first, so the last round is likely to find the goal soon.
#
# The paper raises the limit to the lowest estimated total cost in the heap, so the first path
# found is the best one. When the costs are almost all different that would mean one round for each
# state, so here the limit goes further if the last round was too short. Then a path isn't always the best one, and the search goes on until no open state can
# improve it.

# When to stop storing states, and how many visited ones to remember after that
struct MemoryLimit
  maxstates::Int64
  tablesize::Int64
end

_isfull(limit::MemoryLimit, astar_state) = length(astar_state.nodes) >= limit.maxstates

# A round with a limit that could be too high is interrupted when it expands this many times the
# states of the longest one before it. A round that expands less than `MIN_GROWTH` times makes the
# limit of the next one go further
const MAX_GROWTH = 8
const MIN_GROWTH = 2

mutable struct BoundedSearchState{TState, TCost <: Number, TKey, TStored}
  # what A* did, its nodes don't change anymore
  const stored::TStored
  # the current depth first search. The path starts from an open state, not from the start
  const visits::IDAStarSearchState{TState, TCost, TKey}
  # the best path to the goal found so far, if `found`
  found::Bool
  goal_path::Vector{TState}
  goal_cost::TCost
end

# The complete path to the state that is being visited
function _currentpath(search_state::BoundedSearchState, root)
  path = reconstructpath(search_state.stored.nodes, root)
  return append!(path, @view search_state.visits.path[2:end])
end

function _result(
  search_state::BoundedSearchState{TState, TCost},
  status,
) where {TState, TCost}
  visits = search_state.visits
  found = search_state.found
  return AStarResult{TState, TCost}(
    status,
    found ? search_state.goal_path : visits.best_path,
    found ? search_state.goal_cost : visits.best_cost,
    visits.expanded,
    search_state.stored.opensetsize,
  )
end

# Whether the search of a stored state already covers a visit to the same state
function _isstored(stored::AStarSearchState, statekey, g, reopen_closedset)
  index, _ = _lookup(stored.indexes, stored.nodes, statekey)
  index == 0 && return false
  return stored.nodes[index].g <= g || (stored.closed[index] && !reopen_closedset)
end

# Visit the states below the open one of `entry`, up to `limit`. Returns:
# - the lowest estimated total cost over the limit, or nothing if there isn't any
# - `:success` if the best path was found
# - `:timeout`
# - `:interrupted` after expanding more than `maxexpanded` states in total
# - the wider cost type, if it's needed
function _visit!(
  search_state::BoundedSearchState{TState, TCost, TKey},
  entry,
  limit::TCost,
  maxexpanded,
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
) where {TState, TCost <: Number, TKey}
  stored = search_state.stored
  visits = search_state.visits
  stack = visits.stack
  path = visits.path
  pathkeys = visits.pathkeys
  usetable = !isempty(visits.visited)
  nextlimit::Union{Nothing, TCost} = nothing

  root = stored.nodes[entry.index].data
  empty!(stack)
  push!(
    stack,
    IDAStarNode{TState, TCost, TKey}(
      root,
      key(root),
      entry.g,
      stored.nodes[entry.index].f,
      0,
    ),
  )

  while !isempty(stack)
    node = pop!(stack)
    if search_state.found && node.f >= search_state.goal_cost
      # a path was found after adding this state
      continue
    end
    # go back to the parent of this node
    resize!(path, node.depth)
    resize!(pathkeys, node.depth)
    push!(path, node.data)
    push!(pathkeys, node.statekey)

    if isgoal(node.data, goal) && node.g < limits.upperbound
      search_state.found = true
      search_state.goal_path = _currentpath(search_state, entry.index)
      search_state.goal_cost = node.g
      # `entry` has the lowest estimated total cost, no other state can lead to a better path
      node.g <= entry.f && return :success
      continue
    end

    if timeout < Inf && time() - stored.start_time >= timeout
      return :timeout
    end

    # The stored states have to be checked first: the table must only have the visits that go on.
    # The first state is itself a stored one
    if node.depth > 0 && _isstored(stored, node.statekey, node.g, reopen_closedset)
      continue
    end

    if usetable && _isvisited!(visits, node.statekey, node.g)
      continue
    end

    if visits.expanded >= maxexpanded
      return :interrupted
    end
    visits.expanded += 1

    nodeheuristic = node.f - node.g
    if nodeheuristic < visits.best_heuristic
      visits.best_heuristic = nodeheuristic
      visits.best_path = _currentpath(search_state, entry.index)
      visits.best_cost = node.g
    end

    firstneighbour = length(stack) + 1
    for neighbour in neighbours(node.data)
      neighbourkey = key(neighbour)
      if _inpath(pathkeys, neighbourkey)
        continue
      end

      g = node.g + _checkcost(cost(node.data, neighbour), node.data, neighbour)
      GCost = promote_type(TCost, typeof(g))
      if GCost !== TCost
        return WidenCost{GCost}()
      end

      if g > limits.maxcost
        continue
      end

      estimate = heuristic(neighbour, goal)
      if _isuseless(limits, g, estimate)
        continue
      end
      neighbourheuristic = _applyweight(weight, estimate)
      HCost = promote_type(TCost, typeof(neighbourheuristic))
      if HCost !== TCost
        return WidenCost{HCost}()
      end

      f = g + neighbourheuristic
      if isinf(f) || (search_state.found && f >= search_state.goal_cost)
        # the goal can't be reached from here, or not with a better path
        continue
      elseif f > limit
        nextlimit = isnothing(nextlimit) ? f : min(nextlimit, f)
      else
        push!(
          stack,
          IDAStarNode{TState, TCost, TKey}(neighbour, neighbourkey, g, f, node.depth + 1),
        )
      end
    end
    # the last one is expanded first: reverse them to visit the neighbours in order
    reverse!(stack, firstneighbour)
  end

  return nextlimit
end

# The estimated total cost of the entry number `count` of the heap, or of the last one
function _limit!(openheap::OpenHeap, count)
  skipped = [heappop!(openheap) for _ = 2:min(count, length(openheap))]
  limit = heapfirst(openheap).f
  foreach(entry -> heappush!(openheap, entry), skipped)
  return limit
end

# Go on without storing more states. The arguments after `astar_state` are the ones of `_visit!`
function _continue!(
  memorylimit::MemoryLimit,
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
) where {TState, TCost <: Number, TKey}
  # From now on the cheaper paths to closed states can't be stored to use them later: if there is a
  # `maxcost` or an `upperbound` they always have to be visited, see `_reopen!`
  _reopen!(astar_state)
  reopen_closedset |= _islimited(limits)
  nodes = astar_state.nodes
  openheap = astar_state.openheap
  start = nodes[1].data
  search_state = BoundedSearchState{TState, TCost, TKey, typeof(astar_state)}(
    astar_state,
    IDAStarSearchState{TState, TCost, TKey}(
      IDAStarNode{TState, TCost, TKey}[],
      TState[],
      TKey[],
      fill(
        VisitedEntry{TCost, TKey}(key(start), zero(TCost), 0),
        enable_closedset ? memorylimit.tablesize : 0,
      ),
      0,
      count(astar_state.closed),
      astar_state.start_time,
      reconstructpath(nodes, astar_state.best_index),
      nodes[astar_state.best_index].g,
      astar_state.best_heuristic,
    ),
    false,
    TState[],
    zero(TCost),
  )
  visits = search_state.visits
  # how many entries of the heap decide the limit, and the longest round so far
  entries = 1
  longest = 1

  while !isempty(openheap)
    lowest = heapfirst(openheap).f
    limit = entries == 1 ? lowest : _limit!(openheap, entries)
    visits.iteration += 1
    before = visits.expanded
    # with the lowest limit every state has to be expanded anyway
    maxexpanded = limit > lowest ? before + MAX_GROWTH * longest : typemax(Int64)
    interrupted = false

    while !interrupted && !isempty(openheap) && heapfirst(openheap).f <= limit
      entry = heappop!(openheap)
      if entry.g != nodes[entry.index].g
        # a cheaper path to this node was found after pushing this entry
        continue
      end
      if isinf(entry.f) || (search_state.found && entry.f >= search_state.goal_cost)
        # the same is true for all the others
        return _result(search_state, search_state.found ? :success : :nopath)
      end

      res = _visit!(
        search_state,
        entry,
        limit,
        maxexpanded,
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
      if res isa WidenCost
        return res
      elseif res === :success || res === :timeout
        return _result(search_state, res)
      elseif res isa Symbol # :interrupted
        heappush!(openheap, entry)
        interrupted = true
      elseif isnothing(res)
        astar_state.opensetsize -= 1
      else
        heappush!(openheap, OpenEntry{TCost, TCost}(res, entry.g, entry.index))
      end
    end

    expanded = visits.expanded - before
    if interrupted
      entries = max(entries ÷ 4, 1)
    elseif expanded < MIN_GROWTH * longest
      entries = min(2entries, length(nodes))
    end
    longest = max(longest, expanded)
  end

  return _result(search_state, search_state.found ? :success : :nopath)
end

"""
  memory_bounded_astar(neighbours, start, goal;
                       heuristic=defaultheuristic, cost=defaultcost, isgoal=defaultisgoal, key=identity, timeout=Inf, maxcost=Inf, upperbound=Inf, enable_closedset=true, reopen_closedset=false, weight=1, maxstates=10^6, tablesize=maxstates)

Execute the A* algorithm until it stores `maxstates` states, then go on without storing new ones, with a depth first search like the one of IDA* from each open state.
It finds paths with the same cost as `astar`. The memory it needs depends on `maxstates` and on the length of the path, not on how hard the problem is.

It is the same as `astar` if the limit isn't reached. After that some states are visited more than once, so a higher limit usually means fewer visits.
If the limit is a small part of the states that `astar` would store, avoid it when many paths lead to the same states (e.g. grids and mazes): the same states could be visited so many times that the search doesn't end in a reasonable time.

It returns the same structure as `astar`, with these differences:
- `status`: when it is `:timeout` the path can already reach the goal, but it isn't sure that it is the best one
- `closedsetsize`: after reaching the limit, how many times a state was expanded. The same state can be counted more than once
- `opensetsize`: after reaching the limit, how many of the stored states could still lead to the goal

# Arguments
The arguments are the same as `astar`, except for:
- `maxstates`: how many states to store at most, by default a million. They need 100 to 200 MB if a state is a single number, and more if it's bigger. The limit is checked before expanding a state, so its neighbours can exceed it
- `tablesize`: how many of the states visited after the limit to remember at most, to avoid visiting them again. By default the same as `maxstates`, and 24 bytes for each one are enough if the costs and the keys have 64 bits. 0 disables it. The cost of the path doesn't depend on it
- `enable_closedset`: false also disables the table
- `reopen_closedset`: it gives the same guarantees as in `astar`: enable it if the heuristic is optimistic but not consistent

# References
- Bu, Z. and Korf, R. E. (2019). [A\\*+IDA\\*: A Simple Hybrid Search Algorithm](https://doi.org/10.24963/ijcai.2019/168). Proceedings of the 28th International Joint Conference on Artificial Intelligence, 1206-1212
"""
function memory_bounded_astar(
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
  maxstates = 10^6,
  tablesize = maxstates,
  hashfn = nothing,
)
  key = _choosekey(key, hashfn)
  start_time = _starttime(timeout)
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
      MemoryLimit(maxstates, tablesize),
    ),
  )
end
