# Rover between rocks and sand
#
# A rover has to cross a field in the shortest time: it can't touch the rocks, and it is slower on
# the sand. The positions are continuous, so A* searches on a grid. The path has corners and only a
# few directions, but it goes through the right gaps. There are two ways to make it better: to search again
# on a finer grid, only around the path that is already known, or to move its points freely with an
# optimizer, like `examples/smoothing.jl` does.

module RoverPuzzle

import ..AStarSearchPuzzles: Puzzle
import ..AStarSearchPuzzles: goal, heuristic, moves, neighbours, options, showstate, start

const Position = Tuple{Float64, Float64}

distance(a, b) = hypot(a[1] - b[1], a[2] - b[2])

# ---- Field ----

struct Disk
  center::Position
  radius::Float64
end

struct Field
  width::Float64
  height::Float64
  # the radius of a rock includes the space that the rover needs
  rocks::Vector{Disk}
  # soft areas, that slow the rover down more and more towards their center
  sand::Vector{Disk}
end

const FIELD = Field(
  20,
  12,
  [
    # three barriers with a gap: at the top, at the bottom and in the middle
    [Disk((5.0, y), 0.9) for y = 0.0:1.3:7.8]
    [Disk((10.0, y), 0.9) for y = 4.2:1.3:12.0]
    [Disk((15.0, y), 0.9) for y in (0.0, 1.3, 2.6, 3.9, 8.1, 9.4, 10.7, 12.0)]
    [Disk((2.3, 5.0), 0.7), Disk((7.4, 8.3), 0.8), Disk((12.4, 5.6), 0.6)]
  ],
  [Disk((3.0, 8.0), 1.2), Disk((7.6, 4.6), 1.5), Disk((12.6, 2.6), 1.3)],
)
const START = (1.0, 1.0)
const GOAL = (19.0, 11.0)

# Seconds to travel a meter: 1 where there is no sand, up to 4 in the center of a soft area
slowness(field, p) =
  1 + sum(s -> 3exp(-(distance(p, s.center) / s.radius)^2), field.sand; init = 0.0)

# Seconds to go straight from a point to another, measured in pieces of at most 10 cm
function traveltime(field, a, b)
  pieces = max(1, ceil(Int, 10distance(a, b)))
  point(t) = a .+ t .* (b .- a)
  middles = ((i - 0.5) / pieces for i = 1:pieces)
  return distance(a, b) * sum(t -> slowness(field, point(t)), middles) / pieces
end

traveltime(field, path) =
  sum(i -> traveltime(field, path[i], path[i + 1]), 1:(length(path) - 1))

# How far a straight move goes inside a rock, 0 if it doesn't touch it
function depth(rock::Disk, a, b)
  ab = b .- a
  # the closest point to the center of the rock
  t = sum((rock.center .- a) .* ab) / max(sum(abs2, ab), eps())
  closest = a .+ clamp(t, 0, 1) .* ab
  return max(0.0, rock.radius - distance(closest, rock.center))
end

depth(field::Field, a, b) = sum(rock -> depth(rock, a, b), field.rocks; init = 0.0)

inside(field, (x, y)) = 0 <= x <= field.width && 0 <= y <= field.height

# ---- Path on the grid ----

# The state is the cell of the grid, in integers: the sums of decimal positions wouldn't always give
# the same number for the same place
const Cell = Tuple{Int, Int}

# The moves of at most `reach` cells for each axis. A move in the same direction as a shorter one, such as
# (2, 2), isn't needed
directions(reach) = [(x, y) for x = (-reach):reach for y = (-reach):reach if gcd(x, y) == 1]

# The cells of the grid that are at most `width` meters away from a path
function corridor(path, step, width)
  cells = Set{Cell}()
  # with only one position it is the area around it
  for (a, b) in zip(path, [path[2:end]; path[end]])
    (x1, x2), (y1, y2) = minmax.(a, b)
    columns = ceil(Int, (x1 - width) / step):floor(Int, (x2 + width) / step)
    rows = ceil(Int, (y1 - width) / step):floor(Int, (y2 + width) / step)
    # a rock as large as the corridor touches the move
    near(cell) = depth(Disk(step .* cell, width), a, b) > 0
    union!(cells, Iterators.filter(near, Iterators.product(columns, rows)))
  end
  return cells
end

# ---- Smooth path ----

# `n` points at the same distance along the path, without the first and the last one
function waypoints(path, n)
  lengths = cumsum([0.0; [distance(path[i], path[i + 1]) for i = 1:(length(path) - 1)]])
  return map(1:n) do k
    target = lengths[end] * k / (n + 1)
    i = searchsortedlast(lengths, target)
    t = (target - lengths[i]) / (lengths[i + 1] - lengths[i])
    return path[i] .+ t .* (path[i + 1] .- path[i])
  end
end

# A smooth curve through all the points (Catmull-Rom spline), as a list of short straight moves
function curve(points; pieces = 10)
  # the curve between two points also depends on the previous and on the next one
  extended = [points[1], points..., points[end]]
  res = Position[points[1]]
  for i = 1:(length(points) - 1), k = 1:pieces
    a, b, c, d = extended[i:(i + 3)]
    t = k / pieces
    push!(
      res,
      @. (2b + (c - a) * t + (2a - 5b + 4c - d) * t^2 + (3b - a - 3c + d) * t^3) / 2
    )
  end
  return res
end

# ---- Puzzle ----

"""
    Rover(field = FIELD, start = START, goal = GOAL; step = 0.5, reach = 1)

A rover that crosses a field in the shortest time, going around the rocks and slowing down on the sand.
It moves on a grid with a point every `step` meters: the finer it is, the shorter the path. `start` and
`goal` are positions in meters, moved to the closest points of the grid, that can't be in a rock. A move
goes up to `reach` points away on each axis: with 1 there are 8 directions, with 2 they are 16, with 3
they are 32, and the path has fewer corners.

The field is an `AStarSearchPuzzles.RoverPuzzle.Field(width, height, rocks, sand)`, with vectors of
`AStarSearchPuzzles.RoverPuzzle.Disk(center, radius)`.

A state is the pair of the column and the row of a point, from 0, and the cost is the time in seconds.
`AStarSearchPuzzles.RoverPuzzle.positions(puzzle, path)` returns the path in meters. A move is its
direction, such as `"N"` or `"SE"`, or `"NNE"` for two points to the north and one to the east. In the text `@` is the rover, `X` the goal, `#` the rocks and `~`
the sand.

    Rover(puzzle::Rover, path; step = puzzle.step / 2, reach = puzzle.reach, width = 4step)

The same problem on a finer grid, but only with the points at most `width` meters away from `path`, that is
the one in the result of `solve` for `puzzle`. It explores far fewer points than the whole finer grid, so
it can be repeated until the path is precise enough. The result is the best path near the previous one:
if the first grid is too coarse to see a narrow gap, no other launch will use it.

```julia
puzzle = Rover()
result = solve(puzzle)
for reach in (3, 4, 5, 5)
  puzzle = Rover(puzzle, result.path; reach)
  result = solve(puzzle)
end
```
"""
struct Rover <: Puzzle
  field::Field
  step::Float64
  reach::Int
  directions::Vector{Cell}
  start::Cell
  goal::Cell
  # the only cells where the rover can go, or nothing if it can go everywhere
  cells::Union{Nothing, Set{Cell}}
end

function Rover(
  field::Field = FIELD,
  start = START,
  goal = GOAL;
  step = 0.5,
  reach = 1,
  cells = nothing,
)
  step > 0 || throw(ArgumentError("the step has to be positive"))
  reach >= 1 || throw(ArgumentError("the reach has to be at least 1"))
  ends = map((start, goal)) do position
    cell = Cell(round.(Int, position ./ step))
    inside(field, step .* cell) || throw(ArgumentError("$position is out of the field"))
    depth(field, step .* cell, step .* cell) == 0 ||
      throw(ArgumentError("$position is in a rock"))
    return cell
  end
  return Rover(field, step, reach, directions(reach), ends..., cells)
end

function Rover(
  puzzle::Rover,
  path;
  step = puzzle.step / 2,
  reach = puzzle.reach,
  width = 4step,
)
  step > 0 || throw(ArgumentError("the step has to be positive"))
  width >= step || throw(ArgumentError("the width has to be at least as long as the step"))
  ends = (puzzle.step .* puzzle.start, puzzle.step .* puzzle.goal)
  cells = corridor(positions(puzzle, path), step, width)
  return Rover(puzzle.field, ends...; step, reach, cells)
end

positions(puzzle::Rover, path) = Position[puzzle.step .* cell for cell in path]

start(puzzle::Rover) = puzzle.start
goal(puzzle::Rover) = puzzle.goal

function neighbours(puzzle::Rover, cell)
  (; field, step, cells) = puzzle
  # the check of the rocks is the slowest one
  free(next) =
    (isnothing(cells) || next in cells) &&
    inside(field, step .* next) &&
    depth(field, step .* cell, step .* next) == 0
  return filter(free, [cell .+ direction for direction in puzzle.directions])
end

# a straight line without sand is always faster
heuristic(puzzle::Rover) = (a, b) -> puzzle.step * distance(a, b)

function options(puzzle::Rover)
  (; field, step) = puzzle
  return (; cost = (a, b) -> traveltime(field, step .* a, step .* b))
end

directionname((x, y)) = (y < 0 ? "S" : "N")^abs(y) * (x < 0 ? "W" : "E")^abs(x)
moves(::Rover, path) = [directionname(b .- a) for (a, b) in zip(path, path[2:end])]

function showstate(io::IO, puzzle::Rover, state)
  (; field, step) = puzzle
  function character(cell)
    position = step .* cell
    return if cell == state
      '@'
    elseif cell == puzzle.goal
      'X'
    elseif depth(field, position, position) > 0
      '#'
    else
      slowness(field, position) > 1.5 ? '~' : '.'
    end
  end
  columns, rows = floor.(Int, (field.width, field.height) ./ step)
  # the first row is at the bottom
  lines = [join(character((x, y)) for x = 0:columns) for y = rows:-1:0]
  return print(io, join(lines, "\n"))
end

end # module
