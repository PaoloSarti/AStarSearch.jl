# A vector stored in a file, that can only grow. The file is mapped in memory: the operating system
# keeps there the parts used recently, as long as there is free memory, and reads the others
# from the disk when they are needed.
#
# It is made of blocks of the same size, each one mapped on its own, so it grows without moving what
# it already contains. Used by the searches that have a `folder` argument.
mutable struct DiskVector{T} <: AbstractVector{T}
  const blocks::Vector{Vector{T}}
  const path::String
  const file::IOStream
  length::Int
end

# Maximum size of a block, in bytes. Linux allows about 65000 mapped blocks for each process
const BLOCKBYTES = 2^24

# The number of elements of a block is a power of 2, with this exponent
@inline _blockbits(::Type{T}) where {T} =
  8 * sizeof(Int) - 1 - leading_zeros(max(BLOCKBYTES ÷ sizeof(T), 1))

function DiskVector{T}(folder) where {T}
  _checkfolder(T, folder)
  # On Windows a file can't be deleted while it's used, see `_close!`. Elsewhere it's deleted
  # immediately: its space is released once nothing uses it, even if Julia is killed
  path, file = mktemp(folder; cleanup = Sys.iswindows())
  Sys.iswindows() || rm(path)
  return DiskVector{T}(Vector{T}[], path, file, 0)
end

_checkfolder(::Type, ::Nothing) = nothing

function _checkfolder(::Type{T}, folder) where {T}
  isbitstype(T) || throw(
    ArgumentError(
      "with a `folder` the states and the costs must have a fixed size, such as numbers, " *
      "tuples and structs of them: `isbitstype` has to be true for their types",
    ),
  )
  isdir(folder) || throw(ArgumentError("the folder \"$folder\" doesn't exist"))
  return nothing
end

Base.size(vector::DiskVector) = (vector.length,)

@inline function Base.getindex(vector::DiskVector{T}, index::Int) where {T}
  @boundscheck checkbounds(vector, index)
  bits = _blockbits(T)
  return @inbounds vector.blocks[(index - 1) >> bits + 1][(index - 1) & (1 << bits - 1) + 1]
end

@inline function Base.setindex!(vector::DiskVector{T}, value, index::Int) where {T}
  @boundscheck checkbounds(vector, index)
  bits = _blockbits(T)
  @inbounds vector.blocks[(index - 1) >> bits + 1][(index - 1) & (1 << bits - 1) + 1] =
    value
  return vector
end

@inline function Base.push!(vector::DiskVector{T}, value) where {T}
  if vector.length == length(vector.blocks) << _blockbits(T)
    _addblock!(vector)
  end
  vector.length += 1
  @inbounds vector[vector.length] = value
  return vector
end

@noinline function _addblock!(vector::DiskVector{T}) where {T}
  len = 1 << _blockbits(T)
  offset = length(vector.blocks) * len * sizeof(T)
  _reserve!(vector.file, len * sizeof(T))
  block = Mmap.mmap(vector.file, Vector{T}, len, offset; grow = false)
  _advise!(block, :random)
  push!(vector.blocks, block)
  return nothing
end

# Make a file longer, with space that is really available on the disk. Otherwise, when the disk is full,
# the operating system would only find out while the search writes in the block, and it would kill
# Julia. This throws an error instead
function _reserve!(file, bytes)
  # not all the file systems have it. If the disk is full, `_writezeros!` fails too
  _allocate!(file, bytes) || _writezeros!(file, bytes)
  return nothing
end

# Writing zeros has the same effect, but then Linux can put the file in memory in parts larger than 4 kB,
# and write a whole one on the disk each time that a state in it changes. A search with little memory
# wrote 20 times more data. Returns whether it worked
function _allocate!(file, bytes)
  Sys.islinux() && Sys.WORD_SIZE == 64 || return false
  offset = filesize(file)
  return ccall(:posix_fallocate, Cint, (Cint, Int64, Int64), fd(file), offset, bytes) == 0
end

function _writezeros!(file, bytes)
  seekend(file)
  written = write(file, zeros(UInt8, bytes))
  flush(file)
  message = "not enough space on the disk for the states of the search"
  written == bytes && filesize(file) >= bytes || throw(SystemError(message))
  return nothing
end

# Tell the operating system how a block will be read. By default it also reads what comes after each
# state, that is only useful when reading all of them in order
function _advise!(block, order)
  Sys.isunix() || return nothing
  Mmap.madvise!(block, order == :random ? Mmap.MADV_RANDOM : Mmap.MADV_SEQUENTIAL)
  return nothing
end

# What Mmap attaches the end of the mapping to
_mapping(block) = @static VERSION >= v"1.11" ? block.ref.mem : block

# Release the memory and the space on the disk without waiting for the garbage collector, that
# doesn't know about them. The vector can't be used anymore: reading a block would kill Julia
function _close!(vector::DiskVector)
  for block in vector.blocks
    finalize(_mapping(block))
  end
  empty!(vector.blocks)
  vector.length = 0
  close(vector.file)
  Sys.iswindows() && rm(vector.path)
  return nothing
end

_close!(::Vector) = nothing

# Where a search stores its nodes: in a file inside `folder`, or in memory if it is `nothing`
_newnodes(::Type{TNode}, ::Nothing) where {TNode} = TNode[]
_newnodes(::Type{TNode}, folder) where {TNode} = DiskVector{TNode}(folder)
_nodestype(::Type{TNode}, ::Nothing) where {TNode} = Vector{TNode}
_nodestype(::Type{TNode}, _) where {TNode} = DiskVector{TNode}
