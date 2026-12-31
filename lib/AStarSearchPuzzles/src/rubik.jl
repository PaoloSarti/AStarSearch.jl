# Rubik's Cube
#
# Find the fewest turns that solve a cube. A turn of a face by 90 degrees in either direction, or
# by 180 degrees, counts as one: there are 18 of them, and about 4.3 * 10^19 cubes. Every cube can
# be solved in at most 20 turns, but most of them need 17 or 18, that takes too long to be found
# here: this puzzle is for cubes scrambled with about 12 turns.

module RubikPuzzle

using AStarSearch
using Random
import ..AStarSearchPuzzles: Once, Puzzle
import ..AStarSearchPuzzles: goal, heuristic, moves, neighbours, showstate, start

# ---- Stickers and turns ----

# The cube has 8 corners with 3 stickers each and 12 edges with 2 stickers each, while the centres
# of the faces never move. Both kinds have 24 stickers in total.
#
# A sticker is a position in space, with coordinates from -1 to 1, and the direction it faces.
# Stickers of the same corner or edge are consecutive, and the ones of a corner are always in
# counterclockwise order when looking at it from outside, so that a turn can't change their order
function stickers(kind)
  count = kind == :corner ? 3 : 2
  positions = [
    (x, y, z) for
    x in (-1, 0, 1), y in (-1, 0, 1), z in (-1, 0, 1) if abs(x) + abs(y) + abs(z) == count
  ]
  return [
    (position, ntuple(i -> i == axis ? position[axis] : 0, 3)) for position in positions for
    axis in (prod(position) < 0 ? (3, 2, 1) : (1, 2, 3)) if position[axis] != 0
  ]
end

const CORNERS = stickers(:corner)
const EDGES = stickers(:edge)

# A quarter turn around an axis, for a position or a direction
function rotate(vector, axis)
  a, b = mod1(axis + 1, 3), mod1(axis + 2, 3)
  return ntuple(i -> i == a ? -vector[b] : i == b ? vector[a] : vector[i], 3)
end

# Where each sticker goes after `quarters` quarter turns of a face, numbering them from 0
function turned(stickers, axis, side, quarters)
  return map(stickers) do (position, direction)
    if position[axis] == side
      for _ = 1:quarters
        position, direction = rotate(position, axis), rotate(direction, axis)
      end
    end
    return findfirst(==((position, direction)), stickers) - 1
  end
end

const FACES = [(1, 1), (1, -1), (2, 1), (2, -1), (3, 1), (3, -1)]
const FACENAMES = "RLUDFB"
# Quarter turns for the three turns of a face, clockwise when looking at it from outside: the
# rotation is counterclockwise when looking from the positive side of the axis
const TURNS = [(axis, side, side == 1 ? 4 - n : n) for (axis, side) in FACES for n = 1:3]
const TURNNAMES = [face * suffix for face in FACENAMES for suffix in ("", "2", "'")]

# Number of the place where each sticker goes: one column for each turn
turntable(stickers) = reduce(hcat, [UInt8.(turned(stickers, turn...)) for turn in TURNS])
const CORNERTURNS = turntable(CORNERS)
const EDGETURNS = turntable(EDGES)

# ---- State representation ----

# The state says where the first sticker of each corner and edge is: this also tells where the other
# ones are. Each place takes 5 bits, starting from the lowest ones
struct Cube
  corners::UInt64
  edges::UInt64
end

Base.hash(cube::Cube, h::UInt) = hash(cube.corners, hash(cube.edges, h))

place(places, i) = (places >> 5(i - 1)) % Int & 0x1f

pack(places) =
  foldr((place, packed) -> packed << 5 | UInt64(place), places; init = UInt64(0))

const SOLVED = Cube(pack(0:3:21), pack(0:2:22))

function turnpieces(places, turns, turn, count)
  res = zero(places)
  for shift = 0:5:5(count - 1)
    res |= UInt64(turns[(places >> shift) & 0x1f + 1, turn]) << shift
  end
  return res
end

turn(cube::Cube, t) = Cube(
  turnpieces(cube.corners, CORNERTURNS, t, 8),
  turnpieces(cube.edges, EDGETURNS, t, 12),
)

nextcubes(cube::Cube) = [turn(cube, t) for t in eachindex(TURNS)]

# "R U2 F'": turn the right face clockwise, the upper one by 180 degrees and the front one
# counterclockwise
function apply(cube::Cube, turns::AbstractString)
  for name in split(turns)
    t = findfirst(==(name), TURNNAMES)
    isnothing(t) && throw(ArgumentError("\"$name\" isn't one of $(join(TURNNAMES, ", "))"))
    cube = turn(cube, t)
  end
  return cube
end

# ---- Pattern databases ----

# A pattern is where a group of corners, or of edges, are: the turns are the same as the ones of the
# whole cube. A turn moves pieces of more groups, so their costs can't be added, and the
# heuristic is the highest one
#
# The numbers of stickers and of pieces are in `Val`s, so that the code is compiled for them.
function piecesdatabase(turns, first, ::Val{STICKERS}, ::Val{COUNT}) where {STICKERS, COUNT}
  pieces = length(axes(turns, 1)) ÷ STICKERS
  # In which position each piece is, and which one of the stickers of that position is its first one
  function index(places)
    positions = ntuple(i -> place(places, i) ÷ STICKERS, Val(COUNT))
    rotations = ntuple(i -> place(places, i) % STICKERS, Val(COUNT))
    rotation = foldl((total, r) -> total * STICKERS + r, rotations; init = 0)
    return STICKERS^COUNT * (permutationindex(positions, pieces) - 1) + rotation + 1
  end
  return PatternDatabase(
    places -> (turnpieces(places, turns, t, COUNT) for t in eachindex(TURNS)),
    pack(STICKERS .* (first - 1 .+ (0:(COUNT - 1)))); # each piece in its own position
    index,
    size = STICKERS^COUNT * permutationcount(COUNT, pieces),
  )
end

# The databases can be made of up to 7 corners, because then there is only one way to place the last
# one, and of two groups of up to 6 edges
struct CubeHeuristic{TCorners, TEdges}
  corners::TCorners
  firstedges::TEdges
  lastedges::TEdges
  edges::Int # in each group
end

function CubeHeuristic(corners = 5, edges = 5)
  tasks = (
    Threads.@spawn(piecesdatabase(CORNERTURNS, 1, Val(3), Val(corners))),
    Threads.@spawn(piecesdatabase(EDGETURNS, 1, Val(2), Val(edges))),
    Threads.@spawn(piecesdatabase(EDGETURNS, 13 - edges, Val(2), Val(edges))),
  )
  return CubeHeuristic(fetch.(tasks)..., edges)
end

# The databases are made for SOLVED. The turns between two cubes only depend on where the pieces of
# the first one are compared with the second one, so with another goal it is enough to rename the
# pieces and the stickers, as if the goal was the solved cube
function relative(places, goal, stickers, count)
  res = zero(places)
  for i = 1:count
    # `goal` has the first sticker of piece i in this position, in the place of another sticker
    position, rotation = divrem(place(goal, i), stickers)
    # so that position has the first sticker when the one of piece i is rotated back
    now, nowrotation = divrem(place(places, i), stickers)
    renamed = stickers * now + mod(nowrotation - rotation, stickers)
    res |= UInt64(renamed) << 5position
  end
  return res
end

relative(cube::Cube, goal::Cube) =
  Cube(relative(cube.corners, goal.corners, 3, 8), relative(cube.edges, goal.edges, 2, 12))

function (heuristic::CubeHeuristic)(cube::Cube, goal::Cube)
  goal == SOLVED || (cube = relative(cube, goal))
  return max(
    heuristic.corners(cube.corners),
    heuristic.firstedges(cube.edges),
    heuristic.lastedges(cube.edges >> 5(12 - heuristic.edges)),
  )
end

# ---- Drawing ----

# The faces of the unfolded cube:
#
#     U
#   L F R B
#     D
#
# For each one: where it is, the center, and the directions of its rows and of its columns
const NET = [
  (0, 1, (0, 1, 0), (0, 0, 1), (1, 0, 0)),    # U
  (1, 0, (-1, 0, 0), (0, -1, 0), (0, 0, 1)),  # L
  (1, 1, (0, 0, 1), (0, -1, 0), (1, 0, 0)),   # F
  (1, 2, (1, 0, 0), (0, -1, 0), (0, 0, -1)),  # R
  (1, 3, (0, 0, -1), (0, -1, 0), (-1, 0, 0)), # B
  (2, 1, (0, -1, 0), (0, 0, -1), (1, 0, 0)),  # D
]

# The name of the face that looks in a direction
facename(direction) =
  FACENAMES[findfirst(((axis, side),) -> direction[axis] == side, FACES)]

# Which face each sticker belongs to, for all the positions and directions
function colors(cube::Cube)
  found = Dict((center, center) => facename(center) for (_, _, center, _, _) in NET)
  for (places, stickers, size) in ((cube.corners, CORNERS, 3), (cube.edges, EDGES, 2))
    for (i, (_, direction)) in enumerate(stickers)
      piece, sticker = divrem(i - 1, size)
      # the stickers of a piece are always in the same order, starting from the first one
      position, rotation = divrem(place(places, piece + 1), size)
      now = size * position + mod(rotation + sticker, size)
      found[stickers[now + 1]] = facename(direction)
    end
  end
  return found
end

function drawcube(io::IO, cube::Cube)
  net = fill(' ', 9, 12)
  found = colors(cube)
  for (facerow, facecol, center, down, right) in NET, row = 1:3, col = 1:3
    position = center .+ (row - 2) .* down .+ (col - 2) .* right
    net[3facerow + row, 3facecol + col] = found[(position, center)]
  end
  return print(io, join((rstrip(join(row, " ")) for row in eachrow(net)), "\n"))
end

# ---- Puzzle ----

"""
    RubiksCube(turns::AbstractString)
    RubiksCube(turns::Integer; rng = Random.default_rng())

The Rubik's Cube, to solve with the fewest turns. The cube is the solved one after some turns, that can
be written as in `"R U2 F'"` or random. A face can be turned clockwise (`R`), by 180 degrees (`R2`) or
counterclockwise (`R'`): right, left, up, down, front and back are `R`, `L`, `U`, `D`, `F` and `B`.
Up to 12 of them are usually solved in some seconds.

A state says where each corner and edge is, and it is displayed as the unfolded cube. The heuristic
is made of pattern databases, that take some seconds the first time, then all the cubes use the same
ones. A move is the name of a turn: `join` them with spaces to get the solution in the usual format.

Larger databases solve harder cubes: pass to `solve`
`heuristic = AStarSearchPuzzles.RubikPuzzle.CubeHeuristic(7, 6)`, that needs some minutes to be made.
"""
struct RubiksCube <: Puzzle
  cube::Cube
end

RubiksCube(turns::AbstractString) = RubiksCube(apply(SOLVED, turns))
RubiksCube(turns::Integer; rng = Random.default_rng()) = RubiksCube(scramble(turns; rng))

# Random turns, without turning the same face twice in a row
function scramble(turns; rng = Random.default_rng())
  names = String[]
  while length(names) < turns
    name = rand(rng, TURNNAMES)
    (isempty(names) || first(name) != first(names[end])) && push!(names, name)
  end
  return join(names, " ")
end

const DEFAULTHEURISTIC = Once(CubeHeuristic)

start(puzzle::RubiksCube) = puzzle.cube
goal(::RubiksCube) = SOLVED
neighbours(::RubiksCube, cube) = nextcubes(cube)
heuristic(::RubiksCube) = DEFAULTHEURISTIC()

moves(::RubiksCube, path) =
  [TURNNAMES[findfirst(==(b), nextcubes(a))] for (a, b) in zip(path, path[2:end])]

showstate(io::IO, ::RubiksCube, cube) = drawcube(io, cube)

end # module
