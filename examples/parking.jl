# Animations of the parking puzzle, for its page in the documentation. The search is in
# AStarSearchPuzzles, as `Parking`
#
#   julia --project=examples examples/parking.jl

using AStarSearch
using AStarSearchPuzzles
using AStarSearchPuzzles.ParkingPuzzle:
  STEERING, STEP, Box, carbox, corners, drive, garage, street
using CairoMakie

const FORWARD = "#257de0"
const BACKWARD = "#f47230"

# The positions between two states, with the last one
function between(a, b; frames)
  distance = STEP * b.gear
  steering = argmin(STEERING) do steering
    next = drive(a, steering, distance)
    return hypot(next.x - b.x, next.y - b.y)
  end
  return [drive(a, steering, distance * i / frames) for i = 1:frames]
end

polygon(box::Box) = Point2f.(collect(corners(box)))

"""
Save an animation of the solution of a puzzle, with the states that the search explored. The path is blue
where the car goes forwards and orange where it goes backwards.
"""
function saveanimation(filename, puzzle; frames = 3, pixels = 30, kwargs...)
  # where the rear axle was, in squares of 20 cm
  explored = Set{Point2f}()
  function search(neighbours, args...; kwargs...)
    return astar(args...; kwargs...) do pose
      push!(explored, 0.2f0 * floor.(Point2f(pose.x, pose.y) / 0.2f0) .+ 0.1f0)
      return neighbours(pose)
    end
  end
  path = solve(puzzle, search; kwargs...).path
  poses = [path[1]; [between(a, b; frames) for (a, b) in zip(path, path[2:end])]...]

  (; width, height, boxes) = puzzle.lot
  figure = Figure(; size = (pixels * width, pixels * height + 16), figure_padding = 8)
  axis = Axis(
    figure[1, 1];
    aspect = DataAspect(),
    limits = (0, width, 0, height),
    backgroundcolor = "#f2f2f2",
  )
  hidedecorations!(axis)
  scatter!(
    axis,
    collect(explored);
    color = "#bfe8de",
    marker = Rect,
    markersize = 0.2,
    markerspace = :data,
  )
  for box in boxes
    poly!(axis, polygon(box); color = "#8c8c8c")
  end
  parked = polygon(carbox(puzzle.goal))
  poly!(axis, parked; color = :transparent, strokecolor = "#191919", strokewidth = 2)

  car = Observable(polygon(carbox(path[1])))
  front = Observable(Point2f[])
  forward, backward = Observable(Point2f[]), Observable(Point2f[])
  lines!(axis, forward; color = FORWARD, linewidth = 3)
  lines!(axis, backward; color = BACKWARD, linewidth = 3)
  poly!(axis, car; color = ("#191919", 0.75))
  lines!(axis, front; color = :white, linewidth = 4)

  wait = 12
  steps = [fill(1, wait); 2:(length(poses) - 1); fill(length(poses), 2wait)]
  return record(figure, filename, steps; framerate = 15, px_per_unit = 1) do i
    box = polygon(carbox(poses[i]))
    car[] = box
    # a line near the front of the car
    front[] = [0.9f0 * box[1] + 0.1f0 * box[2], 0.9f0 * box[4] + 0.1f0 * box[3]]
    # the line is interrupted where the other one is drawn
    for (line, gear) in ((forward, 1), (backward, -1))
      line[] = map(1:i) do j
        # the first point of a part is the end of the previous one
        mine = poses[j].gear == gear || (j < i && poses[j + 1].gear == gear)
        return mine ? Point2f(poses[j].x, poses[j].y) : Point2f(NaN)
      end
    end
  end
end

if abspath(PROGRAM_FILE) == @__FILE__
  images = joinpath(dirname(@__DIR__), "docs", "src", "examples")
  saveanimation(joinpath(images, "parking.gif"), street(; bin = 0.125); weight = 2)
  saveanimation(joinpath(images, "garage.gif"), garage())
end
