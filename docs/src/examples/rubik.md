# Rubik's Cube Example

The [Rubik's Cube](https://en.wikipedia.org/wiki/Rubik%27s_Cube) has about 4.3·10¹⁹ positions. Turning a face by 90 degrees in either direction, or by 180, counts as one turn, so there are 18 of them from every position. [Every cube can be solved in at most 20 turns](https://www.cube20.org), and the goal of this example is to find the fewest.

![The solution of an unfolded cube that needs 8 turns](./rubik.gif)

!!! tip "Speed"
    `astar` expands about 170,000 cubes per second: it solves one that needs 12 turns after 234,887 of them, in 1.4 s. `parallel_idastar` visits about 2 million cubes per second with 4 threads. See [Speed](../speed.md) for the computer and the other puzzles.

This puzzle is in the [puzzles package](../puzzles.md), as `RubiksCube`. The complete code can be found in [`rubik.jl`](https://github.com/PaoloSarti/AStarSearch.jl/blob/main/lib/AStarSearchPuzzles/src/rubik.jl).

## Stickers and Turns

Instead of writing by hand where each piece goes, the turns are computed by rotating the stickers in space:

```julia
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
```

## State Representation

It is enough to know where one sticker of each piece is. There are 24 places for the stickers of the corners, and 24 for the ones of the edges, so each piece takes 5 bits:

```julia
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
```

## Pattern Databases

As in the [24 puzzle](24puzzle.md), a [`PatternDatabase`](@ref) has the exact number of turns needed by some of the pieces, ignoring the others. Here a turn moves 8 pieces, that can be in different groups, so the costs can't be added and the heuristic is the highest one:

```julia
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
```

This is the heuristic that Korf used to solve random cubes for the first time (see the [References](../references.md#Pattern-databases)). With all the corners and two groups of 6 edges the tables have the same averages as in his paper: 8.764 turns for the corners and 7.668 for the edges.

### Any Goal

The turns that go from a cube to another one don't depend on the colors: after renaming the pieces, the second cube becomes the solved one. So the same tables work for any goal, and [`bidirectional_astar`](@ref) can use them for both of its searches:

```julia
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
```

## Solving the Cube

```julia
using AStarSearch, AStarSearchPuzzles

puzzle = RubiksCube("L2 U L F' L2 U B' F D' B F' U'")
result = solve(puzzle)
join(moves(puzzle, result.path), " ") # "U B' F D B F' U' L2 F L' U' L2"
```

The cube is displayed unfolded, with the upper face at the top and the front one below it:

```
julia> RubiksCube("R")
RubiksCube:
      U U F
      U U F
      U U F
L L L F F D R R R U B B
L L L F F D R R R U B B
L L L F F D R R R U B B
      D D B
      D D B
      D D B
```

The first time `solve` makes the databases, with 5 corners and two groups of 5 edges, then all the cubes use the same ones. Larger databases solve harder cubes:

```julia
using AStarSearchPuzzles.RubikPuzzle: CubeHeuristic

heuristic = CubeHeuristic(7, 6)
solve(RubiksCube(14); heuristic)
```

Two sizes of the databases, on the same scrambled cubes. The times to make them are with 2 threads:

| Pieces in the databases                | Memory | Time to make them |
|:-------------------------------------- |:------ |:----------------- |
| 5 corners and two groups of 5 edges    | 8 MB   | 4 s               |
| All the corners, two groups of 6 edges | 173 MB | 105 s             |

| Turns of the scramble | Best solution | `astar`, small databases | `bidirectional_astar`, small | `astar`, large | `bidirectional_astar`, large |
|:--------------------- |:------------- |:------------------------ |:---------------------------- |:-------------- |:---------------------------- |
| 12                    | 12            | 2.0 s                    | 1.5 s                        | 0.02 s         | 0.05 s                       |
| 13                    | 13            | more than 12 s           | more than 12 s               | 0.6 s          | 0.8 s                        |
| 14                    | 12            | 3.9 s                    | 2.0 s                        | 0.06 s         | 0.2 s                        |
| 14                    | 13            | more than 12 s           | more than 12 s               | 0.3 s          | 0.6 s                        |
| 16                    | 13            | more than 12 s           | more than 12 s               | 1.6 s          | 1.9 s                        |

Most cubes need 17 or 18 turns, and they are too hard for this example: in Korf's paper the ones with 18 needed from 260 billion to a thousand billion cubes to be explored.
