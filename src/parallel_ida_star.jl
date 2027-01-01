# Each iteration of IDA* is a depth first search of a tree, that can be split among more threads:
# one of them starts from the root, and when some others have nothing to do the busy ones give
# them states from the bottom of their stack. Those are the closest to the root, so they usually
# have the largest trees below them, and few of them have to be given.
#
# The best path is still found, because each iteration visits the same states as `idastar`: it
# only ends when every thread has finished, or when one finds a goal. Every goal in an iteration
# is as good as the others, since the previous one had the highest limit without any.
#
# Each thread has its own table of visited states: nothing is shared while expanding a state, except
# for two numbers that are nearly always only read.

# A state given to another thread, with the path to reach it
struct IDAStarWork{TState, TCost <: Number, TKey}
  node::IDAStarNode{TState, TCost, TKey}
  path::Vector{TState}
  pathkeys::Vector{TKey}
end

# What the threads share during an iteration. The fields that aren't atomic, and all the changes,
# are protected by the lock of `changed`
mutable struct IDAStarPool{TState, TCost <: Number, TKey}
  const changed::Threads.Condition
  const queue::Vector{IDAStarWork{TState, TCost, TKey}}
  # workers that are expanding states
  active::Int
  waiting::Int
  # workers that are waiting and won't find anything in the queue
  @atomic hungry::Int
  # the search is over, or it has to be restarted with another cost type
  @atomic stopped::Bool
end

mutable struct IDAStarWorker{TPool <: IDAStarPool}
  const pool::TPool
  # when it started the current work, or gave away a part of it
  lastshare::UInt64
end

# Sharing takes a few microseconds, that would be wasted on trees that are visited in less time.
# A worker shares its states only after having worked for this time, in nanoseconds
const SHAREINTERVAL = 20_000

function _isstopped(worker::IDAStarWorker)
  # without it, a thread that never allocates would block the others during garbage collection
  GC.safepoint()
  return @atomic :monotonic worker.pool.stopped
end

function _share!(worker::IDAStarWorker, search_state::IDAStarSearchState)
  pool = worker.pool
  stack = search_state.stack
  # this is the only check in most cases
  if (@atomic :monotonic pool.hungry) <= 0 || length(stack) < 2
    return nothing
  end
  now = time_ns()
  if now - worker.lastshare < SHAREINTERVAL
    return nothing
  end
  @lock pool.changed begin
    if pool.hungry > 0
      node = popfirst!(stack)
      # every state in the stack is a neighbour of one in the current path
      path = search_state.path[1:(node.depth)]
      pathkeys = search_state.pathkeys[1:(node.depth)]
      push!(pool.queue, IDAStarWork(node, path, pathkeys))
      _updatehungry!(pool)
      notify(pool.changed; all = false)
    end
  end
  worker.lastshare = now
  return nothing
end

_updatehungry!(pool) = @atomic pool.hungry = pool.waiting - length(pool.queue)

function _stop!(pool::IDAStarPool)
  @lock pool.changed begin
    @atomic pool.stopped = true
    notify(pool.changed)
  end
  return nothing
end

# Wait for something to do. Returns `nothing` when the iteration is over
function _take!(pool::IDAStarPool)
  @lock pool.changed begin
    while isempty(pool.queue) && pool.active > 0 && !pool.stopped
      pool.waiting += 1
      _updatehungry!(pool)
      wait(pool.changed)
      pool.waiting -= 1
    end
    if isempty(pool.queue) || pool.stopped
      return nothing
    end
    work = popfirst!(pool.queue)
    pool.active += 1
    _updatehungry!(pool)
    return work
  end
end

function _finish!(pool::IDAStarPool)
  @lock pool.changed begin
    pool.active -= 1
    if pool.active == 0 && isempty(pool.queue)
      notify(pool.changed)
    end
  end
  return nothing
end

# `limit` means that no state was over it
_lowerlimit(a, b, limit) = a == limit ? b : b == limit ? a : min(a, b)

# What each thread does during an iteration. It returns the same as `_idastar_iteration!`
function _idastar_worker!(pool::IDAStarPool, search_state, limit, params)
  worker = IDAStarWorker(pool, time_ns())
  nextlimit = limit
  try
    while true
      work = _take!(pool)
      if isnothing(work)
        return nextlimit
      end
      worker.lastshare = time_ns()
      copy!(search_state.path, work.path)
      copy!(search_state.pathkeys, work.pathkeys)
      res = _idastar_iteration!(search_state, work.node, limit, params..., worker)
      if res isa AStarResult || res isa WidenCost
        _stop!(pool)
        return res
      end
      nextlimit = _lowerlimit(nextlimit, res, limit)
      _finish!(pool)
    end
  catch
    # one of the functions of the problem failed: don't leave the other threads waiting
    _stop!(pool)
    rethrow()
  end
end

function _parallel_iteration!(
  search_states::Vector{IDAStarSearchState{TState, TCost, TKey}},
  start_node,
  limit,
  params,
) where {TState, TCost, TKey}
  pool = IDAStarPool{TState, TCost, TKey}(
    Threads.Condition(),
    [IDAStarWork(start_node, TState[], TKey[])],
    0,
    0,
    0,
    false,
  )
  tasks = map(search_states) do search_state
    search_state.iteration += 1
    empty!(search_state.stack)
    return Threads.@spawn _idastar_worker!(pool, search_state, limit, params)
  end
  # the compiler doesn't know what a task returns
  Result = Base.promote_op(
    _idastar_worker!,
    typeof(pool),
    eltype(search_states),
    typeof(limit),
    typeof(params),
  )
  try
    return Result[fetch(task)::Result for task in tasks], length(pool.queue)
  finally
    # in case this task was interrupted
    _stop!(pool)
  end
end

function _parallel_result(search_states, status, path, cost, queued)
  return typeof(_result(first(search_states), status, path, cost))(
    status,
    path,
    cost,
    sum(s -> s.expanded, search_states),
    sum(s -> length(s.stack), search_states) + queued,
  )
end

# Same as `_idastar_with_cost_type`, with a search state for each task
function _parallel_idastar_with_cost_type(
  ::Type{TCost},
  start,
  start_key,
  start_heuristic,
  start_time,
  tablesize,
  params::Tuple,
  ntasks,
) where {TCost <: Number}
  starts = [
    _idastar_start(TCost, start, start_key, start_heuristic, start_time, tablesize) for
    _ = 1:ntasks
  ]
  start_node = first(first(starts))
  search_states = last.(starts)

  limit = start_node.f
  while true
    results, queued = _parallel_iteration!(search_states, start_node, limit, params)
    nextlimit = limit
    timeout = false
    widened = nothing
    for res in results
      if res isa AStarResult
        if res.status == :success
          return _parallel_result(search_states, :success, res.path, res.cost, queued)
        end
        timeout = true
      elseif res isa WidenCost
        widened = res
      else
        nextlimit = _lowerlimit(nextlimit, res, limit)
      end
    end

    if !isnothing(widened)
      return _parallel_idastar_with_cost_type(
        _costtype(widened),
        start,
        start_key,
        start_heuristic,
        start_time,
        tablesize,
        params,
        ntasks,
      )
    elseif timeout || nextlimit == limit
      best = argmin(s -> s.best_heuristic, search_states)
      status = timeout ? :timeout : :nopath
      return _parallel_result(search_states, status, best.best_path, best.best_cost, queued)
    end
    limit = nextlimit
  end
end

"""
  parallel_idastar(neighbours, start, goal;
                   heuristic=defaultheuristic, cost=defaultcost, isgoal=defaultisgoal, key=identity, timeout=Inf, maxcost=Inf, upperbound=Inf, enable_closedset=true, reopen_closedset=false, weight=1, tablesize=2^16, ntasks=Threads.nthreads())

Execute the same algorithm as [`idastar`](@ref) with more threads, that split each iteration of the search.
It finds paths with the same cost if the heuristic is optimistic, but when there is more than one it can return a different one each time.

Julia has to be started with more threads, for example with `julia --threads=auto`, otherwise it is as slow as `idastar`. It works well on searches that take at least some milliseconds. Avoid it when many paths lead to the same states (e.g. grids and the Tower of Hanoi), even more than `idastar`: each thread only remembers the states that it visited itself, so they all repeat the same work.

It returns the same structure as `idastar`: `closedsetsize` and `opensetsize` are the totals of all the threads.

# Arguments
The arguments are the same as `idastar`, except for:
- `neighbours`, `heuristic`, `cost`, `isgoal` and `key`: they are called by more threads at the same time, so they have to be thread safe, and so do `==` and `hash` if the states define them. Functions that only read their arguments and constant data always are. The ones that change something outside of them aren't, for example if they save their results in a dictionary, or if they return the same array each time with a different content. States can't be changed after they are returned
- `tablesize`: each task has its own table of this size
- `ntasks`: in how many tasks to split the search, by default one for each thread

If one of the functions throws an error, the search stops and throws a `TaskFailedException` that contains it.

# References
- Rao, V. N., Kumar, V. and Ramesh, K. (1987). [A Parallel Implementation of Iterative-Deepening-A*](https://cdn.aaai.org/AAAI/1987/AAAI87-032.pdf). Proceedings of the 6th National Conference on Artificial Intelligence, 178-182
"""
function parallel_idastar(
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
  ntasks = Threads.nthreads(),
  hashfn = nothing,
)
  key = _choosekey(key, hashfn)
  ntasks >= 1 || throw(ArgumentError("ntasks must be at least 1, not $ntasks"))
  start_time = _starttime(timeout)
  limits = CostLimits(maxcost, upperbound)
  heuristicweight = _checkweight(weight)
  checkedheuristic = _checked(heuristic)
  start_heuristic = _applyweight(heuristicweight, checkedheuristic(start, goal))

  return _parallel_idastar_with_cost_type(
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
    ntasks,
  )
end
