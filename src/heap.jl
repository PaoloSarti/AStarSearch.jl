# Binary min-heap used as the open set of `astar` and `anytime_astar`. The entries are ordered by
# `isless`. The two functions that move an entry up or down follow the ones of DataStructures.jl,
# that has the same MIT license as this package: Copyright (c) 2013 Dahua Lin.
#
# Expanding a state removes the first entry, and then usually adds some of its neighbours, that are
# likely to come early in the order too. So `heappop!` leaves the removed entry at the root, and
# the next `heappush!` replaces it: the new entry stops after a few steps, while filling the root
# as usual, with the last entry, moves that one nearly all the way down again.
mutable struct OpenHeap{TEntry}
  const entries::Vector{TEntry}
  # whether the root was already removed, and is waiting to be replaced
  removedroot::Bool
end

OpenHeap{TEntry}() where {TEntry} = OpenHeap{TEntry}(TEntry[], false)

Base.isempty(heap::OpenHeap) = length(heap) == 0

Base.length(heap::OpenHeap) = length(heap.entries) - heap.removedroot

# Put `entry` at index `i` or above it, moving down the entries that come after it
@inline function _moveup!(entries::Vector, i, entry)
  @inbounds while i > 1
    parent = i >> 1
    isless(entry, entries[parent]) || break
    entries[i] = entries[parent]
    i = parent
  end
  @inbounds entries[i] = entry
  return nothing
end

# Put `entry` at index `i` or below it, moving up the entries that come before it
@inline function _movedown!(entries::Vector, i, entry)
  len = length(entries)
  @inbounds while (left = 2i) <= len
    right = left + 1
    child = right > len || isless(entries[left], entries[right]) ? left : right
    isless(entries[child], entry) || break
    entries[i] = entries[child]
    i = child
  end
  @inbounds entries[i] = entry
  return nothing
end

@inline function heappush!(heap::OpenHeap, entry)
  entries = heap.entries
  if heap.removedroot
    heap.removedroot = false
    _movedown!(entries, 1, entry)
  else
    push!(entries, entry)
    _moveup!(entries, length(entries), entry)
  end
  return heap
end

# Remove and return the first entry. The heap must not be empty
@inline function heappop!(heap::OpenHeap)
  entries = heap.entries
  if heap.removedroot
    # nothing was added since the last time
    last = pop!(entries)
    _movedown!(entries, 1, last)
  end
  heap.removedroot = true
  return first(entries)
end

# The first entry, without removing it. The heap must not be empty
@inline function heapfirst(heap::OpenHeap)
  entries = heap.entries
  if heap.removedroot
    heap.removedroot = false
    last = pop!(entries)
    _movedown!(entries, 1, last)
  end
  return first(entries)
end

# Restore the order after changing `heap.entries` directly
function heapify!(heap::OpenHeap)
  entries = heap.entries
  heap.removedroot = false
  for i = (length(entries) >> 1):-1:1
    _movedown!(entries, i, entries[i])
  end
  return heap
end
