# Rubik's Cube
#
# Find the fewest turns that solve a cube. A turn of a face by 90 degrees in either direction, or
# by 180 degrees, counts as one: there are 18 of them, and about 4.3 * 10^19 cubes. Every cube can
# be solved in at most 20 turns, but most of them need 17 or 18, that takes too long to be found
# here: this example is for cubes scrambled with about 12 turns.

using Random
using AStarSearch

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

neighbours(cube::Cube) = [turn(cube, t) for t in eachindex(TURNS)]

# "R U2 F'": turn the right face clockwise, the upper one by 180 degrees and the front one
# counterclockwise
apply(cube::Cube, turns::AbstractString) =
  foldl((c, name) -> turn(c, findfirst(==(name), TURNNAMES)), split(turns); init = cube)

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

function CubeHeuristic(corners, edges)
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

# ---- Scrambled cubes ----

# Random turns, without turning the same face twice in a row
function scramble(turns; seed = nothing)
  rng = isnothing(seed) ? Random.default_rng() : MersenneTwister(seed)
  names = String[]
  while length(names) < turns
    name = rand(rng, TURNNAMES)
    (isempty(names) || first(name) != first(names[end])) && push!(names, name)
  end
  return join(names, " ")
end

# The names of the turns of a path
describe(path) = join(
  [TURNNAMES[findfirst(==(b), neighbours(a))] for (a, b) in zip(path, path[2:end])],
  " ",
)

# ---- Solver ----

function solve(cube::Cube, heuristic; search = astar, timeout = 30)
  time = @elapsed result = search(neighbours, cube, SOLVED; heuristic, timeout)
  solution = result.status == :success ? describe(result.path) : "not found"
  println(
    "$search: $solution ($(result.closedsetsize) cubes explored ",
    "in $(round(time, digits = 2)) s)",
  )
  return result
end

# julia --threads=auto rubik.jl [corners, up to 7] [edges in each group, up to 6]
if abspath(PROGRAM_FILE) == @__FILE__
  corners = parse(Int, get(ARGS, 1, "5"))
  edges = parse(Int, get(ARGS, 2, "5"))
  println("Making the pattern databases")
  @time heuristic = CubeHeuristic(corners, edges)

  for (turns, seed) in ((8, 1), (10, 3), (12, 2), (14, 3))
    names = scramble(turns; seed)
    cube = apply(SOLVED, names)
    println("\n$names, at least $(heuristic(cube, SOLVED)) turns needed")
    for search in (astar, bidirectional_astar)
      solve(cube, heuristic; search)
    end
  end
end
