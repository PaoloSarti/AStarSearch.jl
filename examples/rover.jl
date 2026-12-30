# Rover between rocks and sand
#
# A rover has to cross a field in the shortest time: it can't touch the rocks, and it is slower on
# the sand. The positions are continuous, so A* searches on a grid. The path has corners and only a
# few directions, but it goes through the right gaps: `smoothing.jl` starts from it to find a better
# one, that isn't tied to the grid.

using AStarSearch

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

const DIRECTIONS = [(x, y) for x = -1:1 for y = -1:1 if (x, y) != (0, 0)]

function gridneighbours(field, step, cell::Cell)
  free(next) = inside(field, step .* next) && depth(field, step .* cell, step .* next) == 0
  return filter(free, [cell .+ direction for direction in DIRECTIONS])
end

# The fastest path on a grid with a point every `step` meters. `visit` is called with each cell that
# the search explores
function gridpath(field, start, goal; step = 0.5, visit = cell -> nothing)
  function neighbours(cell)
    visit(cell)
    return gridneighbours(field, step, cell)
  end
  tocell(p) = Cell(round.(Int, p ./ step))
  result = astar(
    neighbours,
    tocell(start),
    tocell(goal);
    # a straight line without sand is always faster
    heuristic = (a, b) -> step * distance(a, b),
    cost = (a, b) -> traveltime(field, step .* a, step .* b),
  )
  return result, Position[step .* cell for cell in result.path]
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

# julia rover.jl
if abspath(PROGRAM_FILE) == @__FILE__
  for step in (0.5, 0.25, 0.125)
    time = @elapsed result, path = gridpath(FIELD, START, GOAL; step)
    println(
      "a point every $step m: $(round(result.cost, digits = 2)) s of travel, ",
      "$(result.closedsetsize) cells explored in $(round(1000time, digits = 1)) ms",
    )
  end
end
