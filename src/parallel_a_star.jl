# Hash distributed A* (HDA*) with threads. Every state belongs to one of the workers, chosen from
# its hash, and only that one stores and expands it. So each worker has its own open and closed
# sets, and the threads only share the inboxes, where they leave the states that belong to others.
#
# The workers expand their own best state, that isn't always the best one of the whole search. This
# has two consequences, even if the heuristic is consistent:
# - a cheaper path to a closed state can be found later, so it has to be expanded again
# - the first goal found isn't always the best one: the search ends when no state, either in the
#   open sets or in the inboxes, can improve it

struct ParallelAStarNode{TState, TCost <: Number}
  data::TState
  g::TCost
  # without the weight
  h::TCost
  # The predecessor, that can belong to another worker, see `_nodeid`. 0 for the start.
  # Only expanded nodes are parents of others, and they never change
  parent::Int64
end

# What happened to a node
const PARALLEL_OPEN = 0x00
const PARALLEL_CLOSED = 0x01
# open, but the state was already expanded with a more expensive path
const PARALLEL_REOPENED = 0x02

# A path to a state, for the worker that the state belongs to
struct ParallelAStarMessage{TState, TCost <: Number, TKey}
  data::TState
  key::TKey
  g::TCost
  parent::Int64
end

# Some messages for the same worker, that are sent together
mutable struct ParallelAStarBatch{TState, TCost <: Number, TKey}
  const messages::Vector{ParallelAStarMessage{TState, TCost, TKey}}
  # The lowest estimated total cost of the states that these ones are neighbours of
  f::TCost
end

ParallelAStarBatch{TState, TCost, TKey}() where {TState, TCost, TKey} =
  ParallelAStarBatch(ParallelAStarMessage{TState, TCost, TKey}[], zero(TCost))

Base.isless(b1::ParallelAStarBatch, b2::ParallelAStarBatch) = isless(b1.f, b2.f)

# Where a worker leaves the states for another one. Each pair of workers has its own, so there is no
# need for a lock: while `full` is false only the sender uses it, otherwise only the receiver.
# A whole batch is exchanged each time, without copying the messages
mutable struct ParallelAStarMailbox{TBatch <: ParallelAStarBatch}
  batch::TBatch
  @atomic full::Bool
end

# Where a worker waits for new states when it has nothing else to do
mutable struct ParallelAStarBed{TBatch <: ParallelAStarBatch}
  # its lock protects the other fields, but the atomic ones can also be read without it
  const changed::Threads.Condition
  @atomic sleeping::Bool
  # The batches left here by the workers that went to sleep while their mailbox was still full
  const batches::Vector{TBatch}
  @atomic full::Bool
end

# What the workers share
mutable struct ParallelAStarPool{TBatch <: ParallelAStarBatch, TCost <: Number}
  # `mailboxes[sender, receiver]`
  const mailboxes::Matrix{ParallelAStarMailbox{TBatch}}
  const beds::Vector{ParallelAStarBed{TBatch}}
  # Workers that aren't sleeping. The one that sends a message to a sleeping worker counts it as
  # active before sleeping itself. So when this is 0 there aren't messages either, and nothing can
  # change anymore: the search is over
  @atomic active::Int
  # the search is over, or it has to be restarted with another cost type
  @atomic stopped::Bool
  @atomic timeout::Bool
  # The best goal found: its cost, that is only valid if `found` is true, and its node.
  # The lock protects the changes
  const goal_lock::ReentrantLock
  @atomic found::Bool
  @atomic goal_cost::TCost
  goal_id::Int64
end

function ParallelAStarPool{TBatch, TCost}(ntasks) where {TBatch, TCost}
  return ParallelAStarPool{TBatch, TCost}(
    [ParallelAStarMailbox{TBatch}(TBatch(), false) for _ = 1:ntasks, _ = 1:ntasks],
    [
      ParallelAStarBed{TBatch}(Threads.Condition(), false, TBatch[], false) for _ = 1:ntasks
    ],
    ntasks,
    false,
    false,
    ReentrantLock(),
    false,
    zero(TCost),
    0,
  )
end

# The part of the search of a worker. It is similar to `AStarSearchState`
mutable struct ParallelAStarWorker{TState, TCost <: Number, TKey, TIndex, TNodes}
  const id::Int
  const nodes::TNodes
  const status::Vector{UInt8}
  # can also contain outdated entries, see `OpenEntry`
  const openheap::OpenHeap{OpenEntry{TCost, TCost}}
  # index of the best node for each state, see `_indextype`
  const indexes::TIndex
  # the messages for each worker, itself included, that weren't sent yet
  const outboxes::Vector{ParallelAStarBatch{TState, TCost, TKey}}
  # The messages that were received but not added to the open set yet, see `_receive!`
  const waiting::OpenHeap{ParallelAStarBatch{TState, TCost, TKey}}
  # empty batches to use again, at most `MAXSPARE`
  const spare::Vector{ParallelAStarBatch{TState, TCost, TKey}}
  opensetsize::Int64
  closedsetsize::Int64
  # index of the node with the lowest heuristic, 0 if none was expanded
  best_index::Int64
end

function ParallelAStarWorker{TState, TCost, TKey, TIndex, TNodes}(
  id,
  ntasks,
  folder,
) where {TState, TCost, TKey, TIndex, TNodes}
  TBatch = ParallelAStarBatch{TState, TCost, TKey}
  return ParallelAStarWorker{TState, TCost, TKey, TIndex, TNodes}(
    id,
    _newnodes(eltype(TNodes), folder),
    UInt8[],
    OpenHeap{OpenEntry{TCost, TCost}}(),
    TIndex(),
    [ParallelAStarBatch{TState, TCost, TKey}() for _ = 1:ntasks],
    OpenHeap{TBatch}(),
    TBatch[],
    0,
    0,
    0,
  )
end

# Messages for the same worker are sent together when there are this many, because sending them one
# by one takes more time
const MESSAGEBATCH = 32

# How many empty batches a worker keeps, to use them again. A worker that is behind the others can
# receive thousands of batches, and it doesn't need that many later: keeping them all could take
# more memory than the states
const MAXSPARE = 32

# After this time, in nanoseconds, a worker sends all of its messages. If expanding a state takes
# longer, they are sent after each one
const FLUSHINTERVAL = 50_000

# After this time a worker lets the other tasks of its thread run. It only matters if there are more
# tasks than threads, and then doing it too often takes more time than the search
const YIELDINTERVAL = 1_000_000

# The worker that a state belongs to. The hash is mixed again and the high bits are used, for two
# reasons: a `hash` defined by the user can leave some bits always equal, and all the states of a
# worker have the same bits here, so its index has to use others, see `_spreadhash`
function _owner(key, ntasks)
  mixed = (hash(key) % UInt64) * 0x9e3779b97f4a7c15
  mixed = (mixed ⊻ (mixed >> 32)) * 0xd6e8feb86659fd93
  return ((mixed >> 32) * (ntasks % UInt64)) >> 32 % Int + 1
end

# A number that identifies a node among the ones of all the workers
_nodeid(worker, index, ntasks) = (index - 1) * ntasks + worker

function _node(workers, id)
  index, worker = divrem(id - 1, length(workers))
  return workers[worker + 1].nodes[index + 1]
end

# Whether a state with this estimated total cost can lead to a better path than the best one found
function _canimprove(pool::ParallelAStarPool, f)
  return !(@atomic :acquire pool.found) || f < (@atomic :monotonic pool.goal_cost)
end

function _foundgoal!(pool::ParallelAStarPool, g, id)
  @lock pool.goal_lock begin
    if _canimprove(pool, g)
      @atomic pool.goal_cost = g
      pool.goal_id = id
      @atomic :release pool.found = true
    end
  end
  return nothing
end

function _stop!(pool::ParallelAStarPool)
  @atomic pool.stopped = true
  for bed in pool.beds
    @lock bed.changed notify(bed.changed)
  end
  return nothing
end

# Send the messages for another worker, if it already read the previous ones
function _send!(pool::ParallelAStarPool, worker::ParallelAStarWorker, receiver)
  mailbox = pool.mailboxes[worker.id, receiver]
  if @atomic :acquire mailbox.full
    return nothing
  end
  worker.outboxes[receiver], mailbox.batch = mailbox.batch, worker.outboxes[receiver]
  # The order of this change and of the next check is important, and it is the opposite of the one
  # in `_wait!`: at least one of the two workers sees the change of the other
  @atomic mailbox.full = true
  bed = pool.beds[receiver]
  if @atomic bed.sleeping
    @lock bed.changed _wake!(pool, bed)
  end
  return nothing
end

# The lock of the bed must be held
function _wake!(pool::ParallelAStarPool, bed::ParallelAStarBed)
  if bed.sleeping
    @atomic bed.sleeping = false
    @atomic pool.active += 1
    notify(bed.changed)
  end
  return nothing
end

# Send all the messages, even to the workers that didn't read the previous ones yet.
# Waiting for them, instead, would take a thread away from the others: if there are more tasks than
# threads, the ones that have to read the messages might not run for a long time
function _send_all!(pool::ParallelAStarPool, worker::ParallelAStarWorker)
  for (receiver, outbox) in enumerate(worker.outboxes)
    isempty(outbox.messages) && continue
    bed = pool.beds[receiver]
    @lock bed.changed begin
      push!(bed.batches, outbox)
      @atomic bed.full = true
      _wake!(pool, bed)
    end
    worker.outboxes[receiver] = _emptybatch!(worker)
  end
  return nothing
end

function _emptybatch!(
  worker::ParallelAStarWorker{TState, TCost, TKey},
) where {TState, TCost, TKey}
  isempty(worker.spare) || return pop!(worker.spare)
  return ParallelAStarBatch{TState, TCost, TKey}()
end

# Wait for messages, when there is nothing else to do. Returns whether the search has to go on
function _wait!(pool::ParallelAStarPool, worker::ParallelAStarWorker)
  _send_all!(pool, worker)
  bed = pool.beds[worker.id]
  @lock bed.changed begin
    @atomic bed.sleeping = true
    # look for messages again, now that the others know that they have to wake this worker
    @atomic bed.sleeping =
      !bed.full &&
      !any(mailbox -> (@atomic mailbox.full), view(pool.mailboxes, :, worker.id))
    if bed.sleeping && (@atomic pool.active -= 1) == 0
      # every worker is sleeping
      return false
    end
    while bed.sleeping && !(@atomic pool.stopped)
      wait(bed.changed)
    end
  end
  return !(@atomic pool.stopped)
end

# Add a path to a state to the open set of its worker, unless a cheaper one is already known.
# Returns `nothing`, or the wider cost type that is needed
@inline function _add!(
  pool::ParallelAStarPool,
  worker::ParallelAStarWorker{TState, TCost},
  data,
  key,
  g,
  parent,
  (goal, heuristic, weight, limits, reopen_closedset),
) where {TState, TCost}
  nodes = worker.nodes
  # 0 if the state is not known
  knownindex, place = _lookup(worker.indexes, nodes, key)
  if knownindex == 0
    h = heuristic(data, goal)
    HCost = promote_type(TCost, typeof(weight * h))
    if HCost !== TCost
      return WidenCost{HCost}()
    end
    if (isinf(g + h) || _isuseless(limits, g, h)) && parent != 0
      # the goal can't be reached from here, or not with a cheaper path. The start is always expanded, like in `astar`
      return nothing
    end
    h = convert(TCost, h)
    status = PARALLEL_OPEN
  else
    known = nodes[knownindex]
    if g >= known.g
      return nothing
    end
    h = known.h
    status = worker.status[knownindex]
  end

  isclosed = status == PARALLEL_CLOSED
  if isclosed
    status = PARALLEL_REOPENED
  end
  # A closed state is expanded again only if it's needed to find a path that costs at most `weight`
  # times the best one. No path through it costs less than `g + h`, so it can be ignored
  # if the best path found costs at most `weight * (g + h)`. Without a weight it's the same as `f`
  f = if status == PARALLEL_REOPENED && !reopen_closedset
    convert(TCost, weight * (g + h))
  else
    convert(TCost, g + weight * h)
  end
  if !_canimprove(pool, f)
    return nothing
  end

  node = ParallelAStarNode{TState, TCost}(data, g, h, parent)
  if knownindex == 0 || isclosed
    # a closed node can be the parent of others, so it is not updated but replaced
    push!(nodes, node)
    push!(worker.status, status)
    index = length(nodes)
    _store!(worker.indexes, nodes, key, place, index)
    worker.opensetsize += 1
    worker.closedsetsize -= isclosed
  else
    nodes[knownindex] = node
    index = knownindex
  end
  heappush!(worker.openheap, OpenEntry{TCost, TCost}(f, g, index))
  return nothing
end

# Add all the states in `messages`. The ones that a worker generates for itself are
# also added together after an expansion: it is faster than adding them one by one, probably
# because the processor can read the memory for the next ones in advance
function _add_all!(pool, worker::ParallelAStarWorker, messages, params)
  for message in messages
    res = _add!(pool, worker, message.data, message.key, message.g, message.parent, params)
    if !isnothing(res)
      return res
    end
  end
  return nothing
end

# Get the messages of the other workers, and add to the open set the ones that are needed now.
#
# A worker that is behind the others receives many states from them that have a higher estimated
# total cost than its own, and that could turn out to be useless. If it added all of them, above
# all when the heuristic is slow, it would be even more behind. So a batch waits until the
# worker gets to the cost of the states that generated it.
function _receive!(pool::ParallelAStarPool, worker::ParallelAStarWorker, params)
  waiting = worker.waiting
  openheap = worker.openheap
  for sender in eachindex(pool.beds)
    mailbox = pool.mailboxes[sender, worker.id]
    if @atomic :acquire mailbox.full
      heappush!(waiting, mailbox.batch)
      mailbox.batch = _emptybatch!(worker)
      @atomic :release mailbox.full = false
    end
  end
  bed = pool.beds[worker.id]
  if @atomic :acquire bed.full
    @lock bed.changed begin
      foreach(batch -> heappush!(waiting, batch), bed.batches)
      empty!(bed.batches)
      @atomic bed.full = false
    end
  end

  while !isempty(waiting) &&
        (isempty(openheap) || heapfirst(waiting).f <= heapfirst(openheap).f)
    batch = heappop!(waiting)
    # no path through the states that generated them can be better, so these ones can't either
    if _canimprove(pool, batch.f)
      res = _add_all!(pool, worker, batch.messages, params)
      if !isnothing(res)
        return res
      end
    end
    if length(worker.spare) < MAXSPARE
      empty!(batch.messages)
      push!(worker.spare, batch)
    end
  end
  return nothing
end

# What each task does. Returns `nothing`, or the wider cost type that is needed
function _parallel_astar_worker!(
  pool::ParallelAStarPool,
  worker::ParallelAStarWorker{TState, TCost},
  start_time,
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
) where {TState, TCost}
  ntasks = length(pool.beds)
  nodes = worker.nodes
  openheap = worker.openheap
  addparams = (goal, heuristic, weight, limits, reopen_closedset)
  lastflush = lastyield = time_ns()

  while true
    (@atomic :monotonic pool.stopped) && return nothing
    # without it, a thread that never allocates would block the others during garbage collection
    GC.safepoint()

    res = _receive!(pool, worker, addparams)
    if !isnothing(res)
      return res
    end

    if !isempty(openheap)
      entry = heappop!(openheap)
      if !_canimprove(pool, entry.f)
        # the other ones can't either
        heappush!(openheap, entry)
        entry = nothing
      end
    else
      entry = nothing
    end
    if isnothing(entry)
      if !_wait!(pool, worker)
        return nothing
      end
      continue
    end

    index = entry.index
    node = nodes[index]
    if entry.g != node.g
      # a cheaper path to this node was found after pushing this entry
      continue
    end
    worker.opensetsize -= 1
    worker.status[index] = PARALLEL_CLOSED
    id = _nodeid(worker.id, index, ntasks)

    if isgoal(node.data, goal) && node.g < limits.upperbound
      _foundgoal!(pool, node.g, id)
      continue
    end

    if timeout < Inf && time() - start_time >= timeout
      if worker.best_index == 0
        worker.best_index = index
      end
      @atomic pool.timeout = true
      return nothing
    end

    if enable_closedset
      worker.closedsetsize += 1
    else
      _delete!(worker.indexes, nodes, key(node.data))
    end

    if worker.best_index == 0 || node.h < nodes[worker.best_index].h
      worker.best_index = index
    end

    for neighbour in neighbours(node.data)
      g = node.g + _checkcost(cost(node.data, neighbour), node.data, neighbour)
      GCost = promote_type(TCost, typeof(g))
      if GCost !== TCost
        return WidenCost{GCost}()
      end

      if _isover(limits, g) || !_canimprove(pool, g)
        continue
      end

      neighbourkey = key(neighbour)
      owner = _owner(neighbourkey, ntasks)
      outbox = worker.outboxes[owner]
      outbox.f = isempty(outbox.messages) ? entry.f : min(outbox.f, entry.f)
      push!(outbox.messages, eltype(outbox.messages)(neighbour, neighbourkey, g, id))
    end

    messages = worker.outboxes[worker.id].messages
    res = _add_all!(pool, worker, messages, addparams)
    if !isnothing(res)
      return res
    end
    empty!(messages)

    now = time_ns()
    flush = now - lastflush >= FLUSHINTERVAL
    for receiver = 1:ntasks
      len = length(worker.outboxes[receiver].messages)
      if len > 0 &&
         (flush || len >= MESSAGEBATCH || (@atomic :monotonic pool.beds[receiver].sleeping))
        _send!(pool, worker, receiver)
      end
    end
    if flush
      lastflush = now
    end
    if now - lastyield >= YIELDINTERVAL
      yield()
      lastyield = now
    end
  end
end

function _parallel_path(workers::Vector{<:ParallelAStarWorker{TState}}, id) where {TState}
  path = TState[]
  while id != 0
    node = _node(workers, id)
    push!(path, node.data)
    id = node.parent
  end
  return reverse!(path)
end

# Same as `_astar_with_cost_type`. `params` are the last arguments of `_parallel_astar_worker!`
function _parallel_astar_with_cost_type(
  ::Type{TCost},
  start::TState,
  start_key::TKey,
  start_time,
  ntasks,
  ::Type{TIndex},
  folder,
  params::Tuple,
) where {TCost <: Number, TState, TKey, TIndex}
  TNode = ParallelAStarNode{TState, TCost}
  # before starting the tasks, to throw its errors directly
  _checkfolder(TNode, folder)
  TBatch = ParallelAStarBatch{TState, TCost, TKey}
  TWorker = ParallelAStarWorker{TState, TCost, TKey, TIndex, _nodestype(TNode, folder)}
  pool = ParallelAStarPool{TBatch, TCost}(ntasks)
  # no worker uses the mailbox for its own messages
  owner = _owner(start_key, ntasks)
  mailbox = pool.mailboxes[owner, owner]
  message = ParallelAStarMessage{TState, TCost, TKey}(start, start_key, zero(TCost), 0)
  push!(mailbox.batch.messages, message)
  @atomic mailbox.full = true

  workers = Vector{TWorker}(undef, ntasks)
  tasks = map(1:ntasks) do id
    return Threads.@spawn begin
      try
        # allocated by its own thread, so that the workers don't write in the same cache lines
        worker = workers[id] = eltype(workers)(id, ntasks, folder)
        _parallel_astar_worker!(pool, worker, start_time, params...)
      finally
        # Either the search is over for everyone, or one of the functions of the problem failed:
        # don't leave the other tasks waiting
        _stop!(pool)
      end
    end
  end
  # the compiler doesn't know what a task returns
  Result = Base.promote_op(
    _parallel_astar_worker!,
    typeof(pool),
    TWorker,
    typeof(start_time),
    map(typeof, params)...,
  )
  res = try
    results = Result[fetch(task)::Result for task in tasks]
    _parallel_result(pool, workers, results)
  finally
    # in case this task was interrupted
    _stop!(pool)
    isnothing(folder) || _closenodes!(workers, tasks)
  end

  if res isa WidenCost
    return _parallel_astar_with_cost_type(
      _costtype(res),
      start,
      start_key,
      start_time,
      ntasks,
      TIndex,
      folder,
      params,
    )
  end
  return res
end

function _parallel_result(
  pool::ParallelAStarPool{TBatch, TCost},
  workers::Vector{<:ParallelAStarWorker{TState}},
  results,
) where {TBatch, TCost, TState}
  for res in results
    res isa WidenCost && return res
  end

  ntasks = length(workers)
  if pool.found
    id = pool.goal_id
  else
    expanded = filter(worker -> worker.best_index != 0, workers)
    best = argmin(worker -> worker.nodes[worker.best_index].h, expanded)
    id = _nodeid(best.id, best.best_index, ntasks)
  end
  return AStarResult{TState, TCost}(
    pool.timeout ? :timeout : pool.found ? :success : :nopath,
    _parallel_path(workers, id),
    _node(workers, id).g,
    sum(worker -> worker.closedsetsize, workers),
    sum(worker -> worker.opensetsize, workers),
  )
end

# If one of the tasks failed the others could still be using their nodes, so this waits for them
function _closenodes!(workers, tasks)
  for (id, task) in enumerate(tasks)
    try
      wait(task)
    catch
      # `fetch` already threw this error, or the user interrupted this wait too: then the
      # garbage collector will release the nodes
    end
    istaskdone(task) && isassigned(workers, id) && _close!(workers[id].nodes)
  end
  return nothing
end

"""
  parallel_astar(neighbours, start, goal;
                 heuristic=defaultheuristic, cost=defaultcost, isgoal=defaultisgoal, key=identity, timeout=Inf, maxcost=Inf, upperbound=Inf, enable_closedset=true, reopen_closedset=false, weight=1, ntasks=Threads.nthreads(), folder=nothing)

Execute the A* algorithm with more threads: each one stores and expands a part of the states, chosen from their hash (it is the HDA* algorithm).
It finds paths with the same cost as `astar` if the heuristic is optimistic, but when there is more than one it can return a different one each time.

Julia has to be started with more threads, for example with `julia --threads=auto`, otherwise it is slower than `astar`. The gain is higher when `neighbours`, `heuristic` and `cost` take more time, because then sending the states to the other threads costs relatively less. It needs a bit more memory than `astar`: if the search doesn't fit in memory, see `folder`, [`parallel_idastar`](@ref) and [`memory_bounded_astar`](@ref).

It returns the same structure as `astar`: `closedsetsize` and `opensetsize` are the totals of all the threads. The status is `:success` only when the search is complete. If the `timeout` ends it after reaching the goal, but before being sure that there isn't a better path, the status is `:timeout` and `path` is the one to the goal.

# Arguments
The arguments are the same as `astar`, except for:
- `neighbours`, `heuristic`, `cost`, `isgoal` and `key`: they are called by more threads at the same time, so they have to be thread safe, and so do `==` and `hash` if the states define them. Functions that only read their arguments and constant data always are. The ones that change something outside of them aren't, for example if they save their results in a dictionary, or if they return the same array each time with a different content. States can't be changed after they are returned
- `heuristic`: it only has to be optimistic, not consistent, even if `reopen_closedset` is false. If it overestimates there is no limit on the cost of the path, and the search can visit the same states many times: use `weight` instead of multiplying the heuristic
- `key`: the `hash` of the keys chooses the thread of each state, so if many states have the same hash the threads don't share the work equally
- `reopen_closedset`: the threads can find a cheaper path to an already visited state even if the heuristic is consistent, and then it is visited again. If this is false (the default) and the `weight` is greater than 1, that only happens when it's needed to find a path that costs at most `weight` times the best one. If it is true it always happens
- `ntasks`: in how many tasks to split the search, by default one for each thread
- `folder`: the same as in `astar`, with a file for each task. If the free memory is only enough for a small part of the states, more threads can help much less

If one of the functions throws an error, the search stops and throws a `TaskFailedException` that contains it.

# References
- Kishimoto, A., Fukunaga, A. and Botea, A. (2013). [Evaluation of a simple, scalable, parallel best-first search strategy](https://doi.org/10.1016/j.artint.2012.10.007). Artificial Intelligence 195, 222-248
- Burns, E., Lemons, S., Ruml, W. and Zhou, R. (2010). [Best-First Heuristic Search for Multicore Machines](https://doi.org/10.1613/jair.3094). Journal of Artificial Intelligence Research 39, 689-743
"""
function parallel_astar(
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
  ntasks = Threads.nthreads(),
  folder = nothing,
  hashfn = nothing,
)
  key = _choosekey(key, hashfn)
  ntasks >= 1 || throw(ArgumentError("ntasks must be at least 1, not $ntasks"))
  start_time = time()
  heuristicweight = _checkweight(weight)
  # the weight is applied later, because it's different for the states expanded again
  checkedheuristic = _checked(heuristic)

  return _parallel_astar_with_cost_type(
    typeof(heuristicweight * checkedheuristic(start, goal)),
    start,
    key(start),
    start_time,
    ntasks,
    _indextype(key, typeof(key(start))),
    folder,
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
      heuristicweight,
    ),
  )
end
