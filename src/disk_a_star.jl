# A* for searches that run for a long time with a limited amount of memory. Everything that grows with
# the search is in files, that are only read and written in long sequences:
#
# - The states are split in buckets by their hash. A bucket has a file with the closed states, and some
#   with the open ones. A worker loads the closed states of a whole bucket in memory, expands its
#   open states, and adds their neighbours to the files of the other buckets. Whether a state was
#   already reached is only checked when its own bucket is loaded (delayed duplicate detection)
# - When a bucket doesn't fit in the memory of a worker, it is split in two
# - The expanded states, with the position of the previous one, are also in another file, that is only
#   read at the end to get the path
#
# The states aren't expanded in the order of A*, but in rounds with a limit on the estimated total
# cost, like in `memory_bounded_astar`. The open states of a bucket are in different files, called
# layers, depending on their estimated total cost: the ones over the limit aren't read until it is
# raised. There can be many paths to the same state in a layer, so when it has doubled in size they
# are read only to remove the useless ones. A state is expanded again if a cheaper path to it is found, and the search ends when no open state can lead to a better
# path than the best one found. So the order only changes how long the search takes.

# A path to a state, that wasn't expanded yet
struct DiskAStarNode{TState, TCost <: Number}
  data::TState
  g::TCost
  # without the weight
  h::TCost
  # Number of the previous state among the expanded ones, 0 for the start.
  # In memory it is `DISK_CLOSED` for the states that were already expanded
  parent::Int64
end

const DISK_CLOSED = -1

struct DiskClosedState{TState, TCost <: Number}
  data::TState
  g::TCost
end

struct DiskExpandedState{TState}
  data::TState
  parent::Int64
end

# To use a `CompactIndex` also with a custom `key`, that is computed again each time from the state
struct KeyedNodes{TNode, TFunction}
  nodes::Vector{TNode}
  key::TFunction
end

@inline Base.getindex(keyed::KeyedNodes, index) =
  (; data = keyed.key(@inbounds keyed.nodes[index].data))

# A file with some open states, and what is known about them without reading it
mutable struct DiskOpenFile{TCost <: Number}
  const path::String
  count::Int64
  # the lowest estimated total cost
  minf::TCost
  # how many there were after removing the useless ones
  unique::Int64
  # the estimated total cost of some of the states, chosen at random
  const sample::Vector{TCost}
end

const DISKSAMPLE = 32

# how many bits of the hash can be used to split the buckets
const DISKMAXDEPTH = 48

DiskOpenFile{TCost}(path) where {TCost} =
  DiskOpenFile{TCost}(path, 0, zero(TCost), 0, TCost[])

mutable struct DiskBucket{TCost <: Number}
  # protects the files, that other workers can write while one of them is expanding the bucket
  const lock::ReentrantLock
  const id::Int
  const path::String
  const closedpath::String
  # the bucket has the states with these `depth` highest bits of `_buckethash`
  const prefix::UInt64
  const depth::Int
  # The open states of each layer. The ones of a layer have an estimated total cost higher than the
  # bound of the previous one, or up to the limit when they were written
  const layers::Dict{Int, DiskOpenFile{TCost}}
  # how many files the bucket had, to give a different name to each one
  files::Int
  closed::Int64
  # Whether a worker is using it. Only changed with the lock of the pool
  busy::Bool
  # after a split the states have to go in these ones instead, so the buckets are a binary tree
  @atomic halves::Union{Nothing, NTuple{2, DiskBucket{TCost}}}
end

function DiskBucket{TCost}(folder, id, prefix, depth) where {TCost}
  path = joinpath(folder, string(id))
  return DiskBucket{TCost}(
    ReentrantLock(),
    id,
    path,
    "$path-closed",
    prefix,
    depth,
    Dict{Int, DiskOpenFile{TCost}}(),
    0,
    0,
    false,
    nothing,
  )
end

# The limit on the estimated total cost, and how the states over it are split in layers. It isn't
# modified but replaced, so that a worker can use the same one until it finishes something
struct DiskLimit{TCost <: Number}
  cost::TCost
  # The highest estimated total cost in each layer, in order. There is another layer for the states
  # over the last bound
  bounds::Vector{TCost}
  # the first layer, for all the states up to the limit: `cost` is its bound
  layer::Int
end

# What the workers share
mutable struct DiskAStarPool{TState, TCost <: Number}
  const folder::String
  # protects all the fields that aren't atomic
  const changed::Threads.Condition
  # also the ones that were split
  const buckets::Vector{DiskBucket{TCost}}
  # the first one, that had all the states
  const root::DiskBucket{TCost}
  @atomic limit::DiskLimit{TCost}
  @atomic stopped::Bool
  @atomic timeout::Bool
  # How many bytes were allocated in total at the last garbage collection, and after how many more of
  # them there has to be another one. Julia waits for longer when a lot of memory is in use
  @atomic allocated::Int64
  const maxgarbage::Int64
  expanded::Int64
  # the best goal found, valid if `found`
  @atomic found::Bool
  @atomic goal_cost::TCost
  goal::DiskExpandedState{TState}
end

# The part of the memory left to what the functions of the problem allocate, such as the neighbours
const DISKGARBAGE = 0.1

# Collect the garbage if there is too much of it
function _limitgarbage(pool::DiskAStarPool)
  allocated = Base.gc_bytes()
  if allocated - (@atomic :monotonic pool.allocated) > pool.maxgarbage
    @atomic :monotonic pool.allocated = allocated
    GC.gc(false)
  end
  return nothing
end

# How many elements each part of a worker has. They never grow
struct DiskMemory
  nodes::Int
  slots::Int
  heap::Int
  outbox::Int
  recent::Int
  chunk::Int
end

# At most one of this number of the nodes can be in the open heap
const DISKOPENPART = 4

function DiskMemory(::Type{TState}, ::Type{TCost}, bytes) where {TState, TCost}
  node = sizeof(DiskAStarNode{TState, TCost})
  entry = sizeof(OpenEntry{TCost, TCost})
  # the number of slots is a power of 2: choose the one that leaves space for more nodes
  nodes(slots) = min(
    floor(Int, MAXLOAD * slots),
    floor(Int, (0.6 * bytes - 8 * slots) / (node + entry / DISKOPENPART)),
  )
  slots = argmax(nodes, [2^k for k = 6:max(6, floor(Int, log2(max(bytes / 8, 1))))])
  return DiskMemory(
    max(nodes(slots), 32),
    slots,
    max(nodes(slots) ÷ DISKOPENPART, 32),
    max(floor(Int, 0.2 * bytes / (node + 2 * sizeof(Int32))), 32),
    prevpow(2, max(floor(Int, 0.15 * bytes / sizeof(DiskClosedState{TState, TCost})), 32)),
    # there are 5 of these ones, some with smaller elements
    clamp(floor(Int, 0.05 * bytes / 5 / node), 16, max(16, 2^20 ÷ node)),
  )
end

# The part of the search of a worker, that has a bucket in memory
mutable struct DiskAStarWorker{TState, TCost <: Number}
  const id::Int
  const memory::DiskMemory
  # The states of the bucket that are closed, or open within the limit
  const nodes::Vector{DiskAStarNode{TState, TCost}}
  const index::CompactIndex
  # how many nodes there can be, and how many entries in the open heap, see `_loadclosed!`
  maxnodes::Int
  maxentries::Int
  # The nodes to expand. As in `astar`, there can also be outdated entries of the ones reached again
  # with a cheaper path
  const openheap::OpenHeap{OpenEntry{TCost, TCost}}
  outdated::Int
  # Open states to write in the files, in any order, and what is needed to sort them by bucket
  const outbox::Vector{DiskAStarNode{TState, TCost}}
  const outgroups::Vector{Int32}
  const outorder::Vector{Int32}
  # Some of the states already written, at a position given by the hash: most of the paths to the same
  # state are found close to each other, and don't have to be written again unless they're cheaper
  const recent::Vector{DiskClosedState{TState, TCost}}
  # what is read from the files, or has to be written
  const input::Vector{DiskAStarNode{TState, TCost}}
  const output::Vector{DiskAStarNode{TState, TCost}}
  const closedinput::Vector{DiskClosedState{TState, TCost}}
  const closedoutput::Vector{DiskClosedState{TState, TCost}}
  const historyoutput::Vector{DiskExpandedState{TState}}
  const historypath::String
  expanded::Int64
  reopened::Int64
  # the expanded state with the lowest heuristic, if there is one
  hasbest::Bool
  best::DiskExpandedState{TState}
  best_g::TCost
  best_h::TCost
end

_emptywith(::Type{T}, count) where {T} = sizehint!(T[], count)

function DiskAStarWorker{TState, TCost}(id, folder, memory, start) where {TState, TCost}
  TNode = DiskAStarNode{TState, TCost}
  TClosed = DiskClosedState{TState, TCost}
  TExpanded = DiskExpandedState{TState}
  return DiskAStarWorker{TState, TCost}(
    id,
    memory,
    _emptywith(TNode, memory.nodes),
    CompactIndex(_emptywith(UInt64, memory.slots), 0),
    0,
    0,
    OpenHeap{OpenEntry{TCost, TCost}}(
      _emptywith(OpenEntry{TCost, TCost}, memory.heap),
      false,
    ),
    0,
    _emptywith(TNode, memory.outbox),
    Vector{Int32}(undef, memory.outbox),
    Vector{Int32}(undef, memory.outbox),
    # no path to the start is cheaper than this
    fill(TClosed(start, zero(TCost)), memory.recent),
    Vector{TNode}(undef, memory.chunk),
    _emptywith(TNode, memory.chunk),
    Vector{TClosed}(undef, memory.chunk),
    _emptywith(TClosed, memory.chunk),
    _emptywith(TExpanded, memory.chunk),
    joinpath(folder, "expanded-$id"),
    0,
    0,
    false,
    TExpanded(start, 0),
    zero(TCost),
    zero(TCost),
  )
end

# The bucket of a state is given by the highest bits, and its place among the recent ones by the lowest.
# They have to be different from the ones used by the index, see `_owner`
@inline function _buckethash(key)
  mixed = (hash(key) % UInt64) * 0x9e3779b97f4a7c15
  mixed = (mixed ⊻ (mixed >> 32)) * 0xd6e8feb86659fd93
  return mixed ⊻ (mixed >> 32)
end

# The bucket of a state, among the first `count` ones
@inline function _bucket(pool, hash, count)
  bucket = pool.root
  while true
    halves = @atomic :acquire bucket.halves
    (isnothing(halves) || last(halves).id > count) && return bucket
    bucket = halves[_contains(first(halves), hash) ? 1 : 2]
  end
end

_contains(bucket::DiskBucket, hash) = (hash ⊻ bucket.prefix) >> (64 - bucket.depth) == 0

# Whether a state with this estimated total cost can lead to a better path than the best one found
@inline function _canimprove(pool::DiskAStarPool, f)
  return !(@atomic :acquire pool.found) || f < (@atomic :monotonic pool.goal_cost)
end

@inline _f(node::DiskAStarNode{TState, TCost}, weight) where {TState, TCost} =
  convert(TCost, node.g + _applyweight(weight, node.h))

## Files

# Add the elements of a vector at the end of a file, and empty it
function _append!(path, elements::Vector)
  isempty(elements) && return nothing
  open(path, "a") do file
    GC.@preserve elements unsafe_write(file, pointer(elements), sizeof(elements))
  end
  empty!(elements)
  return nothing
end

# Call `f` with each element of a file, reading some of them at a time in `chunk`
@inline function _foreach(f, path, count, chunk::Vector{T}) where {T}
  count == 0 && return nothing
  file = open(path)
  try
    while count > 0
      # without it, a thread that doesn't allocate would block the others during garbage collection
      GC.safepoint()
      len = min(count, length(chunk))
      GC.@preserve chunk unsafe_read(file, pointer(chunk), len * sizeof(T))
      for i = 1:len
        f(@inbounds chunk[i])
      end
      count -= len
    end
  finally
    close(file)
  end
  return nothing
end

# The lock of the bucket must be held
function _append!(file::DiskOpenFile, nodes::Vector{<:DiskAStarNode}, weight)
  for node in nodes
    f = _f(node, weight)
    file.minf = file.count == 0 ? f : min(file.minf, f)
    file.count += 1
    if length(file.sample) < DISKSAMPLE
      push!(file.sample, f)
    else
      # Every state has the same probability to be in the sample. The generator of the user isn't
      # changed, and the numbers don't have to be good
      random = (file.count % UInt64) * 0x9e3779b97f4a7c15
      position = ((random ⊻ (random >> 29)) % (file.count % UInt64)) % Int + 1
      if position <= DISKSAMPLE
        file.sample[position] = f
      end
    end
  end
  _append!(file.path, nodes)
  return nothing
end

# About how many states have an estimated total cost up to `limit`
function _countwithin(file::DiskOpenFile, limit)
  (file.count == 0 || file.minf > limit) && return 0
  within = count(<=(limit), file.sample)
  return max(1, file.count * within ÷ length(file.sample))
end

# The layer of a state with this estimated total cost
@inline function _layer(limit::DiskLimit, f)
  return f <= limit.cost ? limit.layer : searchsortedfirst(limit.bounds, f)
end

# The file of a layer. The lock of the bucket must be held
function _layerfile!(bucket::DiskBucket{TCost}, layer) where {TCost}
  return get!(bucket.layers, layer) do
    bucket.files += 1
    return DiskOpenFile{TCost}("$(bucket.path)-$(bucket.files)")
  end
end

# Write some open states of a layer, that belong to a bucket or to the ones it was split in
function _write!(pool::DiskAStarPool, bucket::DiskBucket, nodes, layer, key, weight)
  halves = @lock bucket.lock begin
    if isnothing(bucket.halves)
      _append!(_layerfile!(bucket, layer), nodes, weight)
    end
    bucket.halves
  end
  if !isnothing(halves)
    for half in halves
      inhalf = filter(node -> _contains(half, _buckethash(key(node.data))), nodes)
      isempty(inhalf) || _write!(pool, half, inhalf, layer, key, weight)
    end
  end
  empty!(nodes)
  return nothing
end

# Write the open states of the outbox in the files of their buckets
function _flush!(pool::DiskAStarPool, worker::DiskAStarWorker, key, weight)
  outbox = worker.outbox
  isempty(outbox) && return nothing
  # if a bucket is split in the meantime, `_write!` chooses the half
  buckets = @lock pool.changed copy(pool.buckets)
  count = length(buckets)
  groups = worker.outgroups
  order = worker.outorder
  # counting sort
  # each group has the states of a layer of a bucket
  limit = @atomic :acquire pool.limit
  layers = length(limit.bounds) + 2 - limit.layer
  ends = zeros(Int32, count * layers + 1)
  for (i, node) in enumerate(outbox)
    id = _bucket(pool, _buckethash(key(node.data)), count).id
    group = (id - 1) * layers + _layer(limit, _f(node, weight)) - limit.layer + 1
    groups[i] = group
    ends[group + 1] += 1
  end
  cumsum!(ends, ends)
  for i in eachindex(outbox)
    ends[groups[i]] += 1
    order[ends[groups[i]]] = i
  end

  output = worker.output
  current = pool.root
  layer = 0
  for i in eachindex(outbox)
    node = outbox[order[i]]
    if !isempty(output) &&
       (length(output) == worker.memory.chunk || groups[order[i]] != groups[order[i - 1]])
      _write!(pool, current, output, layer, key, weight)
    end
    if isempty(output)
      # not `_bucket`, that can already return a half, while the group has the states of both
      current = buckets[(groups[order[i]] - 1) ÷ layers + 1]
      layer = _layer(limit, _f(node, weight))
    end
    push!(output, node)
  end
  _write!(pool, current, output, layer, key, weight)
  empty!(outbox)
  return nothing
end

@inline function _send!(pool, worker::DiskAStarWorker, node, key, weight)
  push!(worker.outbox, node)
  if length(worker.outbox) == worker.memory.outbox
    _flush!(pool, worker, key, weight)
  end
  return nothing
end

# Replace a bucket with two, that have half of its states each
function _split!(
  pool::DiskAStarPool{TState, TCost},
  worker::DiskAStarWorker,
  bucket::DiskBucket,
  key,
  weight,
) where {TState, TCost}
  depth = bucket.depth + 1
  halves = @lock pool.changed ntuple(2) do i
    prefix = bucket.prefix | (UInt64(i - 1) << (64 - depth))
    half = DiskBucket{TCost}(pool.folder, length(pool.buckets) + 1, prefix, depth)
    # nobody can take it until the files are complete
    half.busy = true
    push!(pool.buckets, half)
    return half
  end
  @lock bucket.lock begin
    for half in halves
      _foreach(bucket.closedpath, bucket.closed, worker.closedinput) do state
        if _contains(half, _buckethash(key(state.data)))
          half.closed += 1
          _add!(worker.closedoutput, state, half.closedpath, worker.memory.chunk)
        end
      end
      _append!(half.closedpath, worker.closedoutput)
      for (layer, file) in bucket.layers
        halffile = _layerfile!(half, layer)
        _foreach(file.path, file.count, worker.input) do node
          if _contains(half, _buckethash(key(node.data)))
            push!(worker.output, node)
            if length(worker.output) == worker.memory.chunk
              _append!(halffile, worker.output, weight)
            end
          end
        end
        _append!(halffile, worker.output, weight)
      end
    end
    rm(bucket.closedpath; force = true)
    foreach(file -> rm(file.path; force = true), values(bucket.layers))
    empty!(bucket.layers)
    @atomic :release bucket.halves = halves
  end
  @lock pool.changed begin
    foreach(half -> half.busy = false, halves)
    notify(pool.changed)
  end
  return nothing
end

# Add an element to a vector, that is written in a file when it has `len` elements
@inline function _add!(elements::Vector, element, path, len)
  push!(elements, element)
  if length(elements) == len
    _append!(path, elements)
  end
  return nothing
end

## Choice of the buckets

# Loading a bucket to expand fewer states than its closed ones divided by this number isn't worth it
const DISKMINWORK = 1000

# A new limit has to add at least this part of the states expanded so far
const DISKGROWTH = 0.2

# how many layers to add at the same time
const DISKLAYERS = 16

# Wait until there is a bucket to expand, and take it. Returns `nothing` when the search is over
function _nextbucket!(pool::DiskAStarPool)
  @lock pool.changed begin
    while !(@atomic pool.stopped)
      limit = (@atomic pool.limit).cost
      best = nothing
      bestwork = 0
      anybusy = false
      for bucket in pool.buckets
        isnothing(bucket.halves) || continue
        if bucket.busy
          anybusy = true
          continue
        end
        work = @lock bucket.lock _work(pool, bucket, limit)
        if work > bestwork
          best = bucket
          bestwork = work
        end
      end
      isworth = !isnothing(best) && bestwork >= best.closed ÷ DISKMINWORK
      if !isworth && _raiselimit!(pool, anybusy)
        continue
      elseif isworth || (!isnothing(best) && !anybusy)
        best.busy = true
        return best
      elseif anybusy
        wait(pool.changed)
      else
        _stop!(pool)
      end
    end
    return nothing
  end
end

# About how many states of a bucket can be expanded with this limit
function _work(pool::DiskAStarPool, bucket::DiskBucket, limit)
  return sum(values(bucket.layers); init = 0) do file
    return _canimprove(pool, file.minf) ? _countwithin(file, limit) : 0
  end
end

# Raise the limit on the estimated total cost. Returns false if no open state is over the current one,
# or if they can't lead to a better path. If some workers are busy they can still find states within
# the limit, that are more likely to be useful: then it is only raised if this adds few of them.
# The lock of the pool must be held
function _raiselimit!(pool::DiskAStarPool{TState, TCost}, anybusy) where {TState, TCost}
  (; cost, bounds, layer) = @atomic pool.limit
  # estimated total costs, each one with the number of states that it represents
  costs = Tuple{TCost, Float64}[]
  for bucket in pool.buckets
    isnothing(bucket.halves) || continue
    @lock bucket.lock for file in values(bucket.layers)
      file.count == 0 && continue
      # the sample might not have the lowest one
      push!(costs, (file.minf, 0.0))
      append!(costs, map(f -> (f, file.count / length(file.sample)), file.sample))
    end
  end
  filter!(((f, _),) -> f > cost && _canimprove(pool, f), costs)
  isempty(costs) && return false
  sort!(costs)

  # the first state over the new limit
  target = max(DISKGROWTH * pool.expanded, 1.0)
  states = cumsum(last.(costs))
  i = min(searchsortedfirst(states, target), length(costs))
  newcost = first(costs[i])
  if newcost <= last(bounds)
    newcost = bounds[searchsortedfirst(bounds, newcost)]
  end
  if anybusy && states[searchsortedlast(first.(costs), newcost)] > 2 * target
    return false
  end

  if newcost > last(bounds)
    # Also choose the bounds of the next layers, for when the limit is raised again. All the states
    # over the last bound were in the same one
    bounds = push!(copy(bounds), newcost)
    layer = length(bounds)
    for _ = 1:DISKLAYERS
      target = states[i] + DISKGROWTH * (pool.expanded + states[i])
      i = searchsortedfirst(states, target)
      i > length(costs) && break
      first(costs[i]) > last(bounds) && push!(bounds, first(costs[i]))
    end
  else
    layer = searchsortedfirst(bounds, newcost)
  end
  @atomic :release pool.limit = DiskLimit(newcost, bounds, layer)
  # there could be work for more than one worker
  notify(pool.changed)
  return true
end

function _stop!(pool::DiskAStarPool)
  @lock pool.changed begin
    @atomic pool.stopped = true
    notify(pool.changed)
  end
  return nothing
end

function _foundgoal!(pool::DiskAStarPool, node::DiskAStarNode)
  @lock pool.changed begin
    if _canimprove(pool, node.g)
      @atomic pool.goal_cost = node.g
      pool.goal = DiskExpandedState(node.data, node.parent)
      @atomic :release pool.found = true
    end
  end
  return nothing
end

## Search

# Remove the outdated entries of the open heap
function _removeoutdated!(worker::DiskAStarWorker)
  heap = worker.openheap
  nodes = worker.nodes
  heap.removedroot && popfirst!(heap.entries)
  filter!(heap.entries) do entry
    node = nodes[entry.index]
    return node.parent != DISK_CLOSED && node.g == entry.g
  end
  heapify!(heap)
  worker.outdated = 0
  return nothing
end

# Add a path to the states in memory, unless a cheaper one is known.
# Returns false if there isn't space for it
@inline function _open!(worker::DiskAStarWorker, node::DiskAStarNode, nodekey, key, weight)
  nodes = worker.nodes
  keyed = KeyedNodes(nodes, key)
  index = worker.index
  heap = worker.openheap
  maxentries = worker.maxentries
  if length(heap.entries) >= maxentries
    # only when there are many of them, because this reads the whole heap
    worker.outdated > maxentries ÷ 2 && _removeoutdated!(worker)
    length(heap.entries) >= maxentries && return false
  end
  knownindex, place = _lookup(index, keyed, nodekey)
  if knownindex == 0
    length(nodes) >= worker.maxnodes && return false
    push!(nodes, node)
    knownindex = length(nodes)
    _store!(index, keyed, nodekey, place, knownindex)
  elseif node.g < nodes[knownindex].g
    if nodes[knownindex].parent == DISK_CLOSED
      worker.reopened += 1
    else
      worker.outdated += 1
    end
    nodes[knownindex] = node
  else
    return true
  end
  heappush!(heap, eltype(heap.entries)(_f(node, weight), node.g, knownindex))
  return true
end

# Load the closed states of a bucket
function _loadclosed!(worker::DiskAStarWorker, bucket::DiskBucket, count, key)
  nodes = worker.nodes
  keyed = KeyedNodes(nodes, key)
  index = worker.index
  empty!(nodes)
  empty!(worker.openheap.entries)
  worker.openheap.removedroot = false
  worker.outdated = 0
  # leave some space for the neighbours that belong to the same bucket
  slots = nextpow(2, max(4 * count, 2^16))
  resize!(index.slots, min(slots, worker.memory.slots))
  fill!(index.slots, 0)
  index.used = 0
  # if many states have the same hash a bucket can't be split forever, and it has to use more memory
  if bucket.depth >= DISKMAXDEPTH
    worker.maxnodes = worker.maxentries = typemax(Int)
  else
    worker.maxnodes = min(worker.memory.nodes, floor(Int, MAXLOAD * length(index.slots)))
    worker.maxentries = worker.memory.heap
  end

  _foreach(bucket.closedpath, bucket.closed, worker.closedinput) do state
    statekey = key(state.data)
    knownindex, place = _lookup(index, keyed, statekey)
    node = eltype(nodes)(state.data, state.g, zero(state.g), DISK_CLOSED)
    if knownindex == 0
      push!(nodes, node)
      _store!(index, keyed, statekey, place, length(nodes))
    elseif state.g < nodes[knownindex].g
      nodes[knownindex] = node
    end
  end

  # the states expanded more times are in the file more times
  if length(nodes) < 0.75 * bucket.closed
    rm(bucket.closedpath)
    for node in nodes
      _add!(
        worker.closedoutput,
        eltype(worker.closedoutput)(node.data, node.g),
        bucket.closedpath,
        worker.memory.chunk,
      )
    end
    _append!(bucket.closedpath, worker.closedoutput)
    bucket.closed = length(nodes)
  end
  return nothing
end

# Take the files of some layers from a bucket
function _take!(condition, bucket::DiskBucket)
  return @lock bucket.lock begin
    layers = sort!([layer for (layer, file) in bucket.layers if condition(file)])
    map(layer -> pop!(bucket.layers, layer), layers)
  end
end

# Whether a layer has many paths that weren't compared with the other ones to the same states
_isredundant(file::DiskOpenFile) = file.count > 2 * file.unique + DISKMINBUCKET

# Remove useless paths from the layers over the limit, comparing them with the states in memory, that
# must all be closed, and with each other. Without enough memory some of them are left
function _removeuseless!(pool, worker::DiskAStarWorker, bucket::DiskBucket, key, weight)
  nodes = worker.nodes
  keyed = KeyedNodes(nodes, key)
  index = worker.index
  layers = @lock bucket.lock begin
    sort!([layer for (layer, file) in bucket.layers if _isredundant(file)])
  end
  # the paths of the first layers are cheaper
  for layer in layers
    file, new = @lock bucket.lock (pop!(bucket.layers, layer), _layerfile!(bucket, layer))
    written = 0
    _foreach(file.path, file.count, worker.input) do node
      _canimprove(pool, _f(node, weight)) || return
      nodekey = key(node.data)
      knownindex, place = _lookup(index, keyed, nodekey)
      if knownindex == 0
        if length(nodes) < worker.maxnodes
          push!(nodes, node)
          _store!(index, keyed, nodekey, place, length(nodes))
        end
      elseif node.g < nodes[knownindex].g
        nodes[knownindex] = node
      else
        return
      end
      written += 1
      push!(worker.output, node)
      if length(worker.output) == worker.memory.chunk
        @lock bucket.lock _append!(new, worker.output, weight)
      end
    end
    @lock bucket.lock begin
      _append!(new, worker.output, weight)
      new.unique = written
    end
    rm(file.path; force = true)
  end
  return nothing
end

# Expand the open states of a bucket. Returns `nothing`, or the wider cost type that is needed
function _expand!(
  pool::DiskAStarPool,
  worker::DiskAStarWorker{TState, TCost},
  bucket::DiskBucket,
  ntasks,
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
  weight,
) where {TState, TCost}
  nodes = worker.nodes
  recent = worker.recent
  # the others can raise it in the meantime
  limit = (@atomic :acquire pool.limit).cost
  files = _take!(file -> file.count > 0 && file.minf <= limit, bucket)
  opencount = sum(file -> _countwithin(file, limit), files; init = 0)
  redundant = @lock bucket.lock begin
    sum(file -> _isredundant(file) ? file.count : 0, values(bucket.layers); init = 0)
  end
  _loadclosed!(worker, bucket, bucket.closed + opencount + redundant, key)
  full = Ref(false)
  for file in files
    _foreach(file.path, file.count, worker.input) do node
      f = _f(node, weight)
      if _canimprove(pool, f) &&
         (f > limit || !_open!(worker, node, key(node.data), key, weight))
        full[] |= f <= limit
        _send!(pool, worker, node, key, weight)
      end
    end
    rm(file.path; force = true)
  end

  while !isempty(worker.openheap)
    # as in `_foreach`
    GC.safepoint()
    if worker.expanded % 32 == 0
      _limitgarbage(pool)
    end
    entry = heappop!(worker.openheap)
    index = entry.index
    node = nodes[index]
    if node.parent == DISK_CLOSED || node.g != entry.g
      worker.outdated -= 1
      continue
    elseif !_canimprove(pool, entry.f)
      # the other ones aren't cheaper
      break
    end

    if isgoal(node.data, goal) && node.g < limits.upperbound
      _foundgoal!(pool, node)
      continue
    end

    nodes[index] = DiskAStarNode{TState, TCost}(node.data, node.g, node.h, DISK_CLOSED)
    expanded = DiskExpandedState{TState}(node.data, node.parent)
    # before the next checks, because the result needs at least one state
    if !worker.hasbest || node.h < worker.best_h
      worker.hasbest = true
      worker.best = expanded
      worker.best_g = node.g
      worker.best_h = node.h
    end
    (@atomic :monotonic pool.stopped) && return nothing
    if timeout < Inf && time() - start_time >= timeout
      @atomic pool.timeout = true
      _stop!(pool)
      return nothing
    end

    # as in `_nodeid`
    id = worker.expanded * ntasks + worker.id
    worker.expanded += 1
    chunk = worker.memory.chunk
    _add!(worker.historyoutput, expanded, worker.historypath, chunk)
    if enable_closedset
      closed = DiskClosedState{TState, TCost}(node.data, node.g)
      _add!(worker.closedoutput, closed, bucket.closedpath, chunk)
      bucket.closed += 1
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
      neighbourhash = _buckethash(neighbourkey)
      position = (neighbourhash & (length(recent) - 1)) % Int + 1
      similar = @inbounds recent[position]
      if similar.g <= g && isequal(key(similar.data), neighbourkey)
        # a path that isn't more expensive was already written
        continue
      end

      h = heuristic(neighbour, goal)
      HCost = promote_type(TCost, typeof(weight * h))
      if HCost !== TCost
        return WidenCost{HCost}()
      end
      if isinf(g + h) || _isuseless(limits, g, h)
        continue
      end
      new = DiskAStarNode{TState, TCost}(neighbour, g, h, id)
      f = _f(new, weight)
      if !_canimprove(pool, f)
        continue
      end
      @inbounds recent[position] = DiskClosedState{TState, TCost}(new.data, g)
      if f > limit || !_contains(bucket, neighbourhash)
        _send!(pool, worker, new, key, weight)
      elseif !_open!(worker, new, neighbourkey, key, weight)
        full[] = true
        _send!(pool, worker, new, key, weight)
      end
    end
  end

  _append!(bucket.closedpath, worker.closedoutput)
  _flush!(pool, worker, key, weight)
  if full[] && length(nodes) >= worker.memory.nodes && bucket.depth < DISKMAXDEPTH
    _split!(pool, worker, bucket, key, weight)
  else
    _removeuseless!(pool, worker, bucket, key, weight)
  end
  return nothing
end

# With more workers, this is how many buckets they need to work at the same time, for each one
const DISKBUCKETS = 4

# Smaller buckets aren't split only to have more of them
const DISKMINBUCKET = 2^14

# Whether a bucket has to be split before expanding it
function _istoolarge(pool::DiskAStarPool, worker::DiskAStarWorker, bucket, ntasks)
  # half of the ones in the tree, because the others were split
  count = @lock pool.changed length(pool.buckets) ÷ 2 + 1
  # there can't be fewer states in a bucket after using all the bits of the hash
  bucket.depth >= DISKMAXDEPTH && return false
  # at least a part of the memory is needed for the open states
  bucket.closed > 0.7 * worker.memory.nodes && return true
  states = @lock bucket.lock begin
    bucket.closed + sum(file -> file.count, values(bucket.layers); init = 0)
  end
  return ntasks > 1 && count < DISKBUCKETS * ntasks && states > DISKMINBUCKET
end

# What each task does. Returns `nothing`, or the wider cost type that is needed
function _disk_astar_worker!(
  pool::DiskAStarPool,
  worker::DiskAStarWorker,
  ntasks,
  start_time,
  params::Tuple,
)
  key = params[6]
  weight = params[end]
  while true
    # if there are more tasks than threads, the others might be waiting for one
    yield()
    bucket = _nextbucket!(pool)
    if isnothing(bucket)
      _append!(worker.historypath, worker.historyoutput)
      return nothing
    end
    before = worker.expanded
    if _istoolarge(pool, worker, bucket, ntasks)
      _split!(pool, worker, bucket, key, weight)
    else
      res = _expand!(pool, worker, bucket, ntasks, start_time, params...)
      if !isnothing(res)
        return res
      end
    end
    @lock pool.changed begin
      pool.expanded += worker.expanded - before
      bucket.busy = false
      notify(pool.changed)
    end
  end
end

# The path to an expanded state, reading the previous ones from the files
function _disk_path(workers::Vector{<:DiskAStarWorker{TState}}, last) where {TState}
  path = [last.data]
  parent = last.parent
  expanded = Vector{DiskExpandedState{TState}}(undef, 1)
  files = map(worker -> open(worker.historypath, "a+"), workers)
  while parent != 0
    index, worker = divrem(parent - 1, length(workers))
    file = files[worker + 1]
    seek(file, index * sizeof(eltype(expanded)))
    GC.@preserve expanded unsafe_read(file, pointer(expanded), sizeof(expanded))
    push!(path, only(expanded).data)
    parent = only(expanded).parent
  end
  foreach(close, files)
  return reverse!(path)
end

# Same as `_astar_with_cost_type`. `params` are the last arguments of `_expand!`
function _disk_astar_with_cost_type(
  ::Type{TCost},
  start::TState,
  start_heuristic,
  start_time,
  folder,
  maxmemory,
  ntasks,
  params::Tuple,
) where {TCost <: Number, TState}
  TNode = DiskAStarNode{TState, TCost}
  isbitstype(TNode) || throw(
    ArgumentError(
      "to write them in a file, the states and the costs must have a fixed size, such as " *
      "numbers, tuples and structs of them: `isbitstype` has to be true for their types",
    ),
  )
  key = params[6]
  weight = params[end]
  TWorker = DiskAStarWorker{TState, TCost}
  # deleted at the end, also if there is an error
  path = mktempdir(folder; prefix = "disk_astar_")
  res = try
    bucket = DiskBucket{TCost}(path, 1, UInt64(0), 0)
    node = TNode(start, zero(TCost), start_heuristic, 0)
    pool = DiskAStarPool{TState, TCost}(
      path,
      Threads.Condition(),
      [bucket],
      bucket,
      DiskLimit(_f(node, weight), [_f(node, weight)], 1),
      false,
      false,
      Base.gc_bytes(),
      max(floor(Int64, DISKGARBAGE * maxmemory), 2^25),
      0,
      false,
      zero(TCost),
      DiskExpandedState{TState}(start, 0),
    )
    _write!(pool, bucket, [node], 1, key, weight)

    memory = DiskMemory(TState, TCost, (1 - DISKGARBAGE) * maxmemory / ntasks)
    workers = Vector{TWorker}(undef, ntasks)
    tasks = map(1:ntasks) do id
      return Threads.@spawn begin
        try
          worker = workers[id] = TWorker(id, path, memory, start)
          _disk_astar_worker!(pool, worker, ntasks, start_time, params)
        finally
          # either the search is over for everyone, or one of the functions of the problem failed
          _stop!(pool)
        end
      end
    end
    # the compiler doesn't know what a task returns
    Result = Base.promote_op(
      _disk_astar_worker!,
      typeof(pool),
      TWorker,
      Int,
      typeof(start_time),
      typeof(params),
    )
    results = try
      Result[fetch(task)::Result for task in tasks]
    finally
      # the files can't be deleted while the other tasks use them
      _stop!(pool)
      foreach(_waitend, tasks)
    end
    _disk_result(pool, workers, results)
  finally
    rm(path; recursive = true, force = true)
  end

  if res isa WidenCost
    return _disk_astar_with_cost_type(
      _costtype(res),
      start,
      start_heuristic,
      start_time,
      folder,
      maxmemory,
      ntasks,
      params,
    )
  end
  return res
end

function _waitend(task)
  try
    wait(task)
  catch
    # `fetch` already threw this error
  end
  return nothing
end

function _disk_result(
  pool::DiskAStarPool{TState, TCost},
  workers,
  results,
) where {TState, TCost}
  for res in results
    res isa WidenCost && return res
  end
  if pool.found
    last = pool.goal
    pathcost = pool.goal_cost
  else
    best = argmin(worker -> worker.best_h, filter(worker -> worker.hasbest, workers))
    last = best.best
    pathcost = best.best_g
  end
  opensetsize = sum(pool.buckets) do bucket
    return isnothing(bucket.halves) ?
           sum(file -> file.count, values(bucket.layers); init = 0) : 0
  end
  return AStarResult{TState, TCost}(
    pool.timeout ? :timeout : pool.found ? :success : :nopath,
    _disk_path(workers, last),
    pathcost,
    sum(worker -> worker.expanded - worker.reopened, workers),
    opensetsize,
  )
end

"""
  disk_astar(neighbours, start, goal; folder,
             maxmemory=2^30, ntasks=Threads.nthreads(), heuristic=defaultheuristic, cost=defaultcost, isgoal=defaultisgoal, key=identity, timeout=Inf, maxcost=Inf, upperbound=Inf, enable_closedset=true, reopen_closedset=false, weight=1)

Execute the A* algorithm keeping the states on the disk instead of in memory, for searches that can run for hours or days.
It finds paths with the same cost as `astar` if the heuristic is optimistic, but when there is more than one it can return a different one each time.

The states are split in groups by their hash. Only the ones of a group for each task are in memory at the same time, and whether a state is already known is only checked when its group is read. The disk is always read and written in long sequences, but a solid state drive is still recommended. If the search fits in memory [`astar`](@ref) and [`parallel_astar`](@ref) are faster.

It returns the same structure as `astar`. `opensetsize` is higher than the number of open states, because it also counts different paths to the same one. The status is `:success` only when the search is complete. If the `timeout` ends it after reaching the goal, but before being sure that there isn't a better path, the status is `:timeout` and `path` is the one to the goal.

# Arguments
The arguments are the same as [`parallel_astar`](@ref), except for:
- `start`: the states and the costs are written in the files as they are in memory, so they must have a fixed size: `isbitstype` has to be true for their types, such as for numbers, tuples of numbers and immutable structs that only contain them
- `folder`: an existing folder for the files. They are in a new folder inside it, that is deleted at the end of the search, also after an error. If Julia is closed before the end you have to delete it: its name starts with `disk_astar_`. The disk needs space for all the states, and if it's full the search ends with an error. On Linux `/tmp` can be in memory
- `maxmemory`: about how many bytes the search can use, by default 1 GB. If your functions create many arrays it can be exceeded by some hundreds of MB, because freed memory isn't always returned immediately to the operating system. It doesn't include Julia itself, that needs some hundreds of MB, and the data of your functions, such as the tables of a heuristic. With more memory the search reads the same states fewer times
- `ntasks`: in how many tasks to split the search, by default one for each thread. They share `maxmemory`
- `key`: it is computed again each time that a state is read, so it should be fast. If many states have the same hash they have to be in memory together, even if they take more than `maxmemory`
- `heuristic`: as in `parallel_astar`, it only has to be optimistic, not consistent
- `reopen_closedset`: it has no effect, a state is always visited again if a cheaper path to it is found
- `timeout`: the files are only deleted after it, so the search can take some seconds more

If one of the functions throws an error, the search stops and throws a `TaskFailedException` that contains it.

# References
- Hatem, M., Burns, E. and Ruml, W. (2018). [Solving Large Problems with Heuristic Search: General-Purpose Parallel External-Memory Search](https://doi.org/10.1613/jair.1.11209). Journal of Artificial Intelligence Research 62, 233-268
"""
function disk_astar(
  neighbours,
  start,
  goal;
  folder,
  maxmemory = 2^30,
  ntasks = Threads.nthreads(),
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
)
  ntasks >= 1 || throw(ArgumentError("ntasks must be at least 1, not $ntasks"))
  maxmemory > 0 || throw(ArgumentError("maxmemory must be positive, not $maxmemory"))
  start_time = _starttime(timeout)
  heuristicweight = _checkweight(weight)
  checkedheuristic = _checked(heuristic)
  start_heuristic = checkedheuristic(start, goal)

  return _disk_astar_with_cost_type(
    typeof(heuristicweight * start_heuristic),
    start,
    start_heuristic,
    start_time,
    folder,
    maxmemory,
    ntasks,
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
      heuristicweight,
    ),
  )
end
