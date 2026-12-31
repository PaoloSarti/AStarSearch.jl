# The searches number their nodes, and need to know which one belongs to a state. A `Dict` from the
# keys of the states to those numbers keeps a copy of every key. When the key is the state itself
# that isn't needed, because the node has it too: a `CompactIndex` only keeps the numbers.
#
# It is a hash table with 8 bytes for each slot, that contain the number of the node and 24 bits of
# the hash of its state. A state is looked up from the slot given by its hash onwards, until its
# node or an empty slot is found. The part of the hash excludes nearly all the nodes of other
# states, and the state of the node is always compared before returning it: states with the same
# hash are never confused.
mutable struct CompactIndex
  # the lowest `NODEBITS` bits are the number of the node, and the others are a part of
  # the hash. The whole slot is 0 if it's empty
  slots::Vector{UInt64}
  # slots that aren't empty
  used::Int
end

# enough for 10^12 nodes, that would take more than 30 TB
const NODEBITS = 40
const NODEMASK = UInt64(1) << NODEBITS - 1

# The part of the slots that can be used. With more of them it takes longer to find an empty one
const MAXLOAD = 0.625

# the number of slots is always a power of 2
CompactIndex() = CompactIndex(zeros(UInt64, GROWBATCH), 0)

# Without a custom `key` the nodes already contain the keys. States that aren't stored directly in the
# nodes, such as arrays, keep the `Dict`: it only has references to them, so there is little to save
_indextype(::typeof(identity), ::Type{TKey}) where {TKey} =
  isbitstype(TKey) ? CompactIndex : Dict{TKey, Int64}
_indextype(_, ::Type{TKey}) where {TKey} = Dict{TKey, Int64}

# A `hash` defined by the user can leave some bits always equal. The highest bits of this product
# depend on all of its bits, so they give the position of a state in the table
@inline _spreadhash(key) = (hash(key) % UInt64) * 0x9e3779b97f4a7c15

@inline _position(spread, slots) = (spread >> (1 + leading_zeros(length(slots)))) % Int

# The bits of the hash in a slot are the ones after the first 24, that are nearly the same for all the
# states in the same position
@inline _hashpart(spread) = (spread << 24) & ~NODEMASK

# The index of the node of a state, or 0 if it isn't known, and where to store the index of a new
# one with `_store!`. The latter is only valid until the next change
@inline function _lookup(index::CompactIndex, nodes, key)
  slots = index.slots
  mask = length(slots) - 1
  spread = _spreadhash(key)
  position = _position(spread, slots)
  hashpart = _hashpart(spread)
  @inbounds while true
    word = slots[position + 1]
    if word == 0
      return 0, (position + 1, hashpart)
    end
    if word & ~NODEMASK == hashpart
      nodeindex = (word & NODEMASK) % Int
      if isequal(nodes[nodeindex].data, key)
        return nodeindex, (position + 1, hashpart)
      end
    end
    position = (position + 1) & mask
  end
end

@inline _lookup(index::Dict, nodes, key) = get(index, key, 0), nothing

# Set the index of the node of a state, that must already be in `nodes`. `place` comes from the
# last `_lookup` of the same key
@inline function _store!(
  index::CompactIndex,
  nodes,
  key,
  (slot, hashpart)::Tuple,
  nodeindex,
)
  slots = index.slots
  @inbounds isnew = slots[slot] == 0
  @inbounds slots[slot] = hashpart | nodeindex % UInt64
  if isnew
    _checkconverted(key, nodes[nodeindex].data)
    index.used += 1
    if index.used > MAXLOAD * length(slots)
      _grow!(index, nodes)
    end
  end
  return nothing
end

@inline _store!(index::Dict, nodes, key, ::Nothing, nodeindex) =
  (index[key] = nodeindex; nothing)

# The nodes convert the states to the type of the start. If this changes them, they would never be
# recognized: a `Dict` doesn't accept them either
@inline _checkconverted(::TState, ::TState) where {TState} = nothing
_checkconverted(key, state) =
  isequal(key, state) ||
  throw(ArgumentError("$key changes when it is converted to the type of the start"))

# The slots after the deleted one are moved back when it's needed to still find them, so that no
# slot is wasted: the table only has to grow when it contains more states
function _delete!(index::CompactIndex, nodes, key)
  slots = index.slots
  mask = length(slots) - 1
  nodeindex, (slot, _) = _lookup(index, nodes, key)
  nodeindex == 0 && return nothing
  empty = position = slot - 1
  @inbounds while true
    position = (position + 1) & mask
    word = slots[position + 1]
    word == 0 && break
    first = _position(_spreadhash(nodes[(word & NODEMASK) % Int].data), slots)
    # how far the slot is from the first one where its state is looked up, and from the empty one
    if (position - first) & mask >= (position - empty) & mask
      slots[empty + 1] = word
      empty = position
    end
  end
  slots[empty + 1] = 0
  index.used -= 1
  return nothing
end

_delete!(index::Dict, nodes, key) = (delete!(index, key); nothing)

# How many hashes `_grow!` computes before using them: the processor can read more nodes at the same
# time if there is nothing else in between. It has to divide the initial number of slots
const GROWBATCH = 64

# Copy the slots in a larger table. The table doesn't have the whole hashes, so they are computed
# again from the nodes. The positions come from the highest bits of the hash, so going through the old
# slots in order also writes the new ones nearly in order: only the nodes are read at random
@noinline function _grow!(index::CompactIndex, nodes)
  old = index.slots
  # small tables grow faster, because they are likely to grow again soon
  slots = zeros(UInt64, length(old) * (length(old) < 2^16 ? 4 : 2))
  mask = length(slots) - 1
  words = Vector{UInt64}(undef, GROWBATCH)
  hashes = Vector{UInt64}(undef, GROWBATCH)
  @inbounds for first = 0:GROWBATCH:(length(old) - 1)
    count = 0
    for i = 1:GROWBATCH
      word = old[first + i]
      # an empty slot is overwritten by the next one, to not have a branch here
      words[count + 1] = word
      count += word != 0
    end
    for i = 1:count
      hashes[i] = _spreadhash(nodes[(words[i] & NODEMASK) % Int].data)
    end
    for i = 1:count
      position = _position(hashes[i], slots)
      while slots[position + 1] != 0
        position = (position + 1) & mask
      end
      slots[position + 1] = words[i]
    end
  end
  index.slots = slots
  return nothing
end

# Reading the nodes at random from the disk would take too long, so this goes through all of them in
# order. It also finds nodes that aren't in the table: the ones replaced by a cheaper path to
# the same state, and the closed ones if the closed set is disabled
@noinline function _grow!(index::CompactIndex, nodes::DiskVector)
  old = index.slots
  slots = zeros(UInt64, length(old) * 2)
  mask = length(slots) - 1
  nodeindex = 0
  for block in nodes.blocks
    _advise!(block, :sequential)
    @inbounds for i = 1:min(length(block), length(nodes) - nodeindex)
      nodeindex += 1
      spread = _spreadhash(block[i].data)
      word = _hashpart(spread) | nodeindex % UInt64
      _contains(old, spread, word) || continue
      position = _position(spread, slots)
      while slots[position + 1] != 0
        position = (position + 1) & mask
      end
      slots[position + 1] = word
    end
    _advise!(block, :random)
  end
  index.slots = slots
  return nothing
end

@inline function _contains(slots, spread, word)
  mask = length(slots) - 1
  position = _position(spread, slots)
  @inbounds while slots[position + 1] != 0
    slots[position + 1] == word && return true
    position = (position + 1) & mask
  end
  return false
end
