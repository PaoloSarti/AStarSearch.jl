# Parking a car
#
# A car can't move sideways: to park between two others it has to find a sequence of curves, often in
# reverse. Its position and its heading are continuous, so the search almost never sees exactly the same
# state twice. The `key` puts the states in small bins, and only the best one of each bin is kept: this is
# the idea of the Hybrid A* algorithm, used for self-driving cars.

module ParkingPuzzle

import ..AStarSearchPuzzles: Puzzle
import ..AStarSearchPuzzles: goal, heuristic, moves, neighbours, options, showstate, start

# ---- Car ----

# Position in meters of the middle of the rear axle, and heading in radians, from 0 (towards x) to 2π.
# The gear is 1 if the car arrived here forwards, -1 backwards and 0 at the start
struct Pose
  x::Float64
  y::Float64
  heading::Float64
  gear::Int
end

Pose(x, y, degrees) = Pose(x, y, mod2pi(deg2rad(degrees)), 0)

# Size of the car in meters. The rear axle is 0.8 m from its back
const LENGTH = 4.2
const WIDTH = 1.8
const OVERHANG = 0.8
# the tightest circle that the rear axle can follow
const RADIUS = 5.0

# Meters of the curve of a move, in the order of the steering: 1 is all to the left, -1 all to the right
const STEP = 0.6
const STEERING = (-1.0, -0.5, 0.0, 0.5, 1.0)

# Where the car arrives after `distance` meters along a circle, or a straight line. The distance is
# negative if it goes backwards
function drive(pose, steering, distance)
  (; x, y, heading) = pose
  gear = Int(sign(distance))
  if steering == 0
    return Pose(x + distance * cos(heading), y + distance * sin(heading), heading, gear)
  end
  radius = RADIUS / steering
  next = heading + distance / radius
  return Pose(
    x + radius * (sin(next) - sin(heading)),
    y - radius * (cos(next) - cos(heading)),
    mod2pi(next),
    gear,
  )
end

# ---- Obstacles ----

# A rectangle with its center, the vector from the center to the middle of its front, and half of its width
struct Box
  x::Float64
  y::Float64
  frontx::Float64
  fronty::Float64
  halfwidth::Float64
end

# An obstacle, such as a parked car or a wall, with its center in `(x, y)`
function Box(x, y, length = LENGTH, width = WIDTH; degrees = 0)
  return Box(x, y, length / 2 * cosd(degrees), length / 2 * sind(degrees), width / 2)
end

# The rectangle of the car
function carbox(pose, margin = 0.0)
  (; x, y, heading) = pose
  dx, dy = cos(heading), sin(heading)
  center, half = LENGTH / 2 - OVERHANG, LENGTH / 2 + margin
  return Box(x + center * dx, y + center * dy, half * dx, half * dy, WIDTH / 2 + margin)
end

# The vector from the center of a box to the middle of its left side
function side(box)
  scale = box.halfwidth / hypot(box.frontx, box.fronty)
  return -box.fronty * scale, box.frontx * scale
end

function corners(box)
  (; x, y, frontx, fronty) = box
  sidex, sidey = side(box)
  return map(((1, 1), (-1, 1), (-1, -1), (1, -1))) do (a, b)
    return (x + a * frontx + b * sidex, y + a * fronty + b * sidey)
  end
end

# Two rectangles are apart if there is a line between them, and it is enough to try the directions of
# their sides
function touch(a::Box, b::Box)
  dx, dy = b.x - a.x, b.y - a.y
  sides = (side(a), side(b))
  fronts = ((a.frontx, a.fronty), (b.frontx, b.fronty))
  # how far a box reaches from its center in a direction
  reach(i, (u, v)) =
    abs(fronts[i][1] * u + fronts[i][2] * v) + abs(sides[i][1] * u + sides[i][2] * v)
  return all((fronts..., sides...)) do (u, v)
    return abs(dx * u + dy * v) <= reach(1, (u, v)) + reach(2, (u, v))
  end
end

struct Lot
  width::Float64
  height::Float64
  boxes::Vector{Box}
end

inside(lot, box) =
  all(((x, y),) -> 0 <= x <= lot.width && 0 <= y <= lot.height, corners(box))

# The collisions are only checked every 20 cm, so the car keeps a distance of 10 cm from the obstacles
const MARGIN = 0.1
const CHECK = 0.2

function isfree(lot, pose)
  box = carbox(pose, MARGIN)
  return inside(lot, box) && !any(obstacle -> touch(box, obstacle), lot.boxes)
end

function canmove(lot, pose, steering, distance)
  checks = ceil(Int, abs(distance) / CHECK)
  return all(i -> isfree(lot, drive(pose, steering, distance * i / checks)), 1:checks)
end

# ---- Search ----

carmoves(lot, pose) = [
  drive(pose, steering, distance) for distance in (STEP, -STEP) for
  steering in STEERING if canmove(lot, pose, steering, distance)
]

# A meter backwards is worth 2 forwards, and so is stopping to change direction
function movecost(a, b)
  return STEP * (b.gear < 0 ? 2 : 1) + (a.gear * b.gear < 0 ? 2 : 0)
end

# The bin of a pose: `size` meters for the position, and 5 degrees for the heading if they are 25 cm. The
# gear is a part of it because it changes the cost of the next move
function bin(pose, size)
  angles = ceil(Int32, 18 / size)
  return (
    floor(Int32, pose.x / size),
    floor(Int32, pose.y / size),
    mod(round(Int32, pose.heading / 2pi * angles), angles),
    Int32(pose.gear),
  )
end

# How much two headings are different, at most π
function turn(a, b)
  difference = abs(a.heading - b.heading)
  return min(difference, 2pi - difference)
end

# The car is parked if it is close enough to the goal
const NEAR = 0.25
const ALIGNED = deg2rad(5)
isparked(pose, goal) =
  hypot(pose.x - goal.x, pose.y - goal.y) <= NEAR && turn(pose, goal) <= ALIGNED

# At least the straight line to the goal, and at least the curve that is needed to turn
function parkingheuristic(pose, goal)
  straight = hypot(pose.x - goal.x, pose.y - goal.y) - NEAR
  curve = RADIUS * (turn(pose, goal) - ALIGNED)
  return max(straight, curve, 0.0)
end

# ---- Puzzle ----

"""
    Parking(lot, start, goal; bin = 0.25)
    Parking()

Park a car between others without touching them. The car can't move sideways: it goes forwards or
backwards, straight or along a curve, with a radius of at least 5 m. Without arguments it parks along a
street, in a space 1.8 m longer than the car.

The lot is an `AStarSearchPuzzles.ParkingPuzzle.Lot(width, height, boxes)`, in meters. The boxes are the
obstacles, such as `AStarSearchPuzzles.ParkingPuzzle.Box(x, y, length = 4.2, width = 1.8; degrees = 0)`,
with the coordinates of their center. `start` and `goal` are an
`AStarSearchPuzzles.ParkingPuzzle.Pose(x, y, degrees)`: the middle of the rear axle and where the front
points to, with 0 to the right and 90 upwards. `AStarSearchPuzzles.ParkingPuzzle.street(space)` and
`AStarSearchPuzzles.ParkingPuzzle.garage()` are two problems ready to use.

A state is a `Pose`, and each move is 60 cm long. The cost is the length in meters, that counts twice
backwards, and 2 more for each change of direction. The car is parked when it is at most 25 cm and 5
degrees away from the goal. A move is the direction and the steering, such as `"backward, half left"`.

The positions are continuous, so the search puts them in bins of `bin` meters, and only keeps the best one
of each bin. With smaller bins it finds better paths, but it is slower. Since the others are thrown away,
the path isn't always the best one, and with large bins it could even not be found. `bidirectional_astar`
can't be used, because the goal isn't a single state.

In the text a character is 50 cm wide and 1 m high. `@` is the car, with an arrow on its front, `X` the
goal and `#` the obstacles.
"""
struct Parking <: Puzzle
  lot::Lot
  start::Pose
  goal::Pose
  bin::Float64

  function Parking(lot, start, goal; bin = 0.25)
    bin > 0 || throw(ArgumentError("the bin has to be positive"))
    for (name, pose) in (("start", start), ("goal", goal))
      isfree(lot, pose) || throw(
        ArgumentError("the $name is out of the lot, or closer than 10 cm to an obstacle"),
      )
    end
    return new(lot, start, goal, bin)
  end
end

Parking(; kwargs...) = street(; kwargs...)

# Park along a street, between two cars that are `space` meters apart
function street(space = 6; kwargs...)
  left = 10.0 # where the space begins
  y = 1.3
  boxes = [
    [Box(left - LENGTH / 2 - i * (LENGTH + 0.6), y) for i = 1:-1:0]
    [Box(left + space + LENGTH / 2 + i * (LENGTH + 0.6), y) for i = 0:1]
    # on the other side of the street
    [Box(x, 6.9) for x in (5.0, 13.0)]
  ]
  lot = Lot(left + space + 2LENGTH + 0.9, 8, boxes)
  goal = Pose(left + (space - LENGTH) / 2 + OVERHANG, y, 0)
  return Parking(lot, Pose(1.2, 3.9, 0), goal; kwargs...)
end

# Enter in reverse in the only free space of a row
function garage(; kwargs...)
  boxes = [
    [Box(x, 2.3; degrees = 90) for x in (2.0, 4.6, 7.2, 12.4, 15.0, 17.6)]
    [Box(x, 11.7; degrees = 90) for x = 2.0:2.6:17.6]
  ]
  return Parking(Lot(20, 14, boxes), Pose(1.2, 7, 0), Pose(9.8, 1.1, 90); kwargs...)
end

start(puzzle::Parking) = puzzle.start
goal(puzzle::Parking) = puzzle.goal
neighbours(puzzle::Parking, pose) = carmoves(puzzle.lot, pose)
heuristic(::Parking) = parkingheuristic
options(puzzle::Parking) =
  (; cost = movecost, isgoal = isparked, key = pose -> bin(pose, puzzle.bin))

const STEERINGNAMES = (", right", ", half right", "", ", half left", ", left")

function movename(a, b)
  distance = STEP * b.gear
  error(i) = (next = drive(a, STEERING[i], distance); hypot(next.x - b.x, next.y - b.y))
  return (b.gear > 0 ? "forward" : "backward") * STEERINGNAMES[argmin(error, 1:5)]
end

moves(::Parking, path) = [movename(a, b) for (a, b) in zip(path, path[2:end])]

# How far a point is from the center of a box, where 1 is the front and its left side
function within(box, x, y)
  (; frontx, fronty, halfwidth) = box
  dx, dy = x - box.x, y - box.y
  half = hypot(frontx, fronty)
  return (dx * frontx + dy * fronty) / half^2,
  (dy * frontx - dx * fronty) / (half * halfwidth)
end

function showstate(io::IO, puzzle::Parking, pose)
  (; lot, goal) = puzzle
  covers(box, x, y) = all(value -> abs(value) <= 1, within(box, x, y))
  car, parked = carbox(pose), carbox(goal)
  arrow = ('>', '^', '<', 'v')[mod1(1 + round(Int, pose.heading / (pi / 2)), 4)]
  function character(x, y)
    covers(car, x, y) && return first(within(car, x, y)) > 0.6 ? arrow : '@'
    any(box -> covers(box, x, y), lot.boxes) && return '#'
    return covers(parked, x, y) ? 'X' : '.'
  end
  # the first row is at the top
  lines = [
    join(character(x, y) for x = 0.25:0.5:(lot.width)) for y = (ceil(lot.height) - 0.5):-1:0
  ]
  return print(io, join(lines, "\n"))
end

end # module
