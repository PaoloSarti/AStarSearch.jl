# A state waiting to be expanded in the current iteration of IDA*
struct IDAStarNode{TState, TCost <: Number, TKey}
  data::TState
  statekey::TKey
  g::TCost
  f::TCost
  # number of steps from the start
  depth::Int64
end

# Entry of the bounded table of visited states
struct VisitedEntry{TCost <: Number, TKey}
  statekey::TKey
  g::TCost
  # iteration of the last visit: the entries of the previous ones are outdated, because now
  # the search can go further from the same state
  iteration::Int64
end

mutable struct IDAStarSearchState{TState, TCost <: Number, TKey}
  # states to expand: at most the neighbours of the states in the current path
  stack::Vector{IDAStarNode{TState, TCost, TKey}}
  # states from the start to the one that is being expanded, and their keys
  path::Vector{TState}
  pathkeys::Vector{TKey}
  # indexed by the hash of the key, a state takes the place of another one when the slot is the
  # same. Empty if the table is disabled
  visited::Vector{VisitedEntry{TCost, TKey}}
  iteration::Int64
  # expanded states in all the iterations
  expanded::Int64
  start_time::Float64
  best_path::Vector{TState}
  best_cost::TCost
  best_heuristic::TCost
end

# Whether the state is in the path. The keys are compared with `isequal`, like in a `Dict`, and
# without stopping at the first match: paths are short and matches are rare,
# so it is faster to compare many keys at once
function _inpath(pathkeys, statekey)
  found = false
  @inbounds @simd for i in eachindex(pathkeys)
    found |= isequal(pathkeys[i], statekey)
  end
  return found
end

# Whether the state was already visited in this iteration with a path that isn't more
# expensive. If it wasn't, this visit is stored in the table
function _isvisited!(
  search_state::IDAStarSearchState{TState, TCost, TKey},
  statekey,
  g,
) where {TState, TCost, TKey}
  visited = search_state.visited
  slot = mod1(hash(statekey), length(visited)) % Int
  entry = visited[slot]
  if entry.iteration == search_state.iteration &&
     isequal(entry.statekey, statekey) &&
     entry.g <= g
    return true
  end
  visited[slot] = VisitedEntry{TCost, TKey}(statekey, g, search_state.iteration)
  return false
end

function _result(
  search_state::IDAStarSearchState{TState, TCost},
  status,
  path,
  cost,
) where {TState, TCost}
  return AStarResult{TState, TCost}(
    status,
    path,
    cost,
    search_state.expanded,
    length(search_state.stack),
  )
end

# Depth first search of the states with an estimated total cost up to `limit`.
# Returns the result if the search is over, otherwise the limit for the next iteration: the
# lowest estimated total cost that was over the limit, or `limit` if there weren't any.
# `path` has to contain the states before `start_node`.
# `parallel_idastar` passes a `worker`, to end the search from another thread and to give it some
# states. Without it the compiler removes the checks
function _idastar_iteration!(
  search_state::IDAStarSearchState{TState, TCost, TKey},
  start_node,
  limit::TCost,
  neighbours,
  goal,
  heuristic,
  cost,
  isgoal,
  key,
  timeout,
  limits,
  weight,
  worker = nothing,
) where {TState, TCost <: Number, TKey}
  stack = search_state.stack
  path = search_state.path
  pathkeys = search_state.pathkeys
  usetable = !isempty(search_state.visited)
  nextlimit = limit
  push!(stack, start_node)

  while !isempty(stack) && (isnothing(worker) || !_isstopped(worker))
    node = pop!(stack)
    # go back to the parent of this node
    resize!(path, node.depth)
    resize!(pathkeys, node.depth)
    push!(path, node.data)
    push!(pathkeys, node.statekey)

    if isgoal(node.data, goal) && node.g < limits.upperbound
      return _result(search_state, :success, path, node.g)
    end

    if timeout < Inf && time() - search_state.start_time >= timeout
      return _result(search_state, :timeout, search_state.best_path, search_state.best_cost)
    end

    if usetable && _isvisited!(search_state, node.statekey, node.g)
      continue
    end

    search_state.expanded += 1

    nodeheuristic = node.f - node.g
    if nodeheuristic < search_state.best_heuristic
      search_state.best_heuristic = nodeheuristic
      search_state.best_path = copy(path)
      search_state.best_cost = node.g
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
      if isinf(f)
        # the goal can't be reached from here
        continue
      elseif f > limit
        nextlimit = nextlimit == limit ? f : min(nextlimit, f)
      else
        push!(
          stack,
          IDAStarNode{TState, TCost, TKey}(neighbour, neighbourkey, g, f, node.depth + 1),
        )
      end
    end
    # the last one is expanded first: reverse them to visit the neighbours in order
    reverse!(stack, firstneighbour)
    isnothing(worker) || _share!(worker, search_state)
  end

  return nextlimit
end

# The first node and the state of a search that hasn't started yet
function _idastar_start(
  ::Type{TCost},
  start::TState,
  start_key::TKey,
  start_heuristic,
  start_time,
  tablesize,
) where {TCost <: Number, TState, TKey}
  start_node =
    IDAStarNode{TState, TCost, TKey}(start, start_key, zero(TCost), start_heuristic, 0)
  search_state = IDAStarSearchState{TState, TCost, TKey}(
    IDAStarNode{TState, TCost, TKey}[],
    TState[],
    TKey[],
    fill(VisitedEntry{TCost, TKey}(start_key, zero(TCost), 0), tablesize),
    0,
    0,
    start_time,
    [start],
    zero(TCost),
    start_heuristic,
  )
  return start_node, search_state
end

# Run the search with the given cost type, restarting it with a wider one if needed, like
# `_astar_with_cost_type`. `params` are the last arguments of `_idastar_iteration!`
function _idastar_with_cost_type(
  ::Type{TCost},
  start,
  start_key,
  start_heuristic,
  start_time,
  tablesize,
  params::Tuple,
) where {TCost <: Number}
  start_node, search_state =
    _idastar_start(TCost, start, start_key, start_heuristic, start_time, tablesize)

  limit = start_node.f
  while true
    search_state.iteration += 1
    res = _idastar_iteration!(search_state, start_node, limit, params...)
    if res isa AStarResult
      return res
    elseif res isa WidenCost
      return _idastar_with_cost_type(
        _costtype(res),
        start,
        start_key,
        start_heuristic,
        start_time,
        tablesize,
        params,
      )
    elseif res == limit
      # no state was over the limit, so there is nothing more to explore
      return _result(search_state, :nopath, search_state.best_path, search_state.best_cost)
    end
    limit = res
  end
end

"""
  idastar(neighbours, start, goal;
          heuristic=defaultheuristic, cost=defaultcost, isgoal=defaultisgoal, key=identity, timeout=Inf, maxcost=Inf, upperbound=Inf, enable_closedset=true, reopen_closedset=false, weight=1, tablesize=2^16)

Execute the IDA* (iterative deepening A*) algorithm to get the best path from the start state to reach a goal condition.
It finds paths with the same cost as `astar`, but it doesn't keep the visited states: the memory it needs only grows with the length of the path.
In exchange it visits the same states more than once: use it when `astar` runs out of memory.

It repeats a depth first search that ignores the states with an estimated total cost over a limit. The limit starts from the heuristic of the start, and each time it is raised to the lowest estimated total cost that was over it.
It works well when many states have the same estimated total cost, such as puzzles in which every move costs 1. Avoid it when:
- the costs are almost all different (e.g. random or floating point numbers), because each iteration could visit just a few more states than the previous one
- many paths lead to the same states (e.g. grids and mazes) and the states are many more than `tablesize`
- paths have many thousands of steps, because each new state is compared with all the ones in the current path, to avoid loops

It returns the same structure as `astar`, with these differences:
- `closedsetsize`: how many times a state was expanded, in all the iterations. The same state can be counted more than once
- `opensetsize`: how many states were still to be expanded in the last iteration

# Arguments
The arguments are the same as `astar`, except for:
- `heuristic`: it only has to be optimistic (never more than the real cost) to be sure to get the best path, even if it's not consistent
- `tablesize`: how many visited states to remember at most, by default 65536 (2^16), a few MB. It is allocated when the search starts. A bigger table avoids more repeated visits, but it is slower to access and it uses more memory; 0 disables it. The cost of the path doesn't depend on it
- `enable_closedset`: false is the same as `tablesize = 0`
- `reopen_closedset`: it has no effect, a state is always visited again when a cheaper path to it is found
- `weight`: prefer integers, because with the others the estimated total costs are almost all different (see above)

# References
- Korf, R. E. (1985). [Depth-first iterative-deepening: An optimal admissible tree search](https://doi.org/10.1016/0004-3702%2885%2990084-0). Artificial Intelligence 27(1), 97-109
- Reinefeld, A. and Marsland, T. A. (1994). [Enhanced Iterative-Deepening Search](https://doi.org/10.1109/34.297950). IEEE Transactions on Pattern Analysis and Machine Intelligence 16(7), 701-710
"""
function idastar(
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
  tablesize = 2^16,
  hashfn = nothing,
)
  key = _choosekey(key, hashfn)
  start_time = _starttime(timeout)
  limits = CostLimits(maxcost, upperbound)
  heuristicweight = _checkweight(weight)
  checkedheuristic = _checked(heuristic)
  start_heuristic = _applyweight(heuristicweight, checkedheuristic(start, goal))

  return _idastar_with_cost_type(
    typeof(start_heuristic),
    start,
    key(start),
    start_heuristic,
    start_time,
    enable_closedset ? tablesize : 0,
    (
      neighbours,
      goal,
      checkedheuristic,
      cost,
      isgoal,
      key,
      timeout,
      limits,
      heuristicweight,
    ),
  )
end
