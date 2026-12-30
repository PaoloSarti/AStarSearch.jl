# Smooth path of a rover, from the one on the grid
#
# The second part of `rover.jl`: the optimizers of Metaheuristics.jl move the points of the path to
# reduce the travel time. They need a good start, that is the path found by A*.

using CairoMakie
using Metaheuristics
using Random

include("rover.jl")

# ---- Optimization ----

# The optimizer works on a vector of numbers: x and y of each waypoint
tovector(points) = collect(Iterators.flatten(points))
topoints(v) = [(v[i], v[i + 1]) for i = 1:2:length(v)]

"""
Move the waypoints of a path to reduce the travel time. If `path` is `nothing` it starts from random
points. `logger` is called with the state of the optimizer at each iteration.
"""
function smooth(
  field,
  start,
  goal,
  path;
  n = 12,
  seed = 1,
  evaluations = 40_000,
  logger = _ -> nothing,
)
  smoothpath(v) = curve([start; topoints(v); goal])
  # the time to minimize, and how much the path goes inside the rocks, that has to be 0
  function objective(v)
    points = smoothpath(v)
    inrocks = sum(i -> depth(field, points[i], points[i + 1]), 1:(length(points) - 1))
    return traveltime(field, points), [inrocks], [0.0]
  end

  options = Options(; seed, f_calls_limit = evaluations, iterations = evaluations)
  optimizer = ECA(; N = 100, options)
  limits = repeat([field.width, field.height], n)
  if !isnothing(path)
    # the path and some variations of it: the optimizer needs different solutions to combine
    rng = Xoshiro(seed)
    original = tovector(waypoints(path, n))
    for i = 1:100
      candidate = clamp.(original .+ (i > 1) * 0.3 .* randn(rng, 2n), 0, limits)
      set_user_solutions!(optimizer, candidate, objective(candidate))
    end
  end
  result =
    optimize(objective, boxconstraints(lb = zeros(2n), ub = limits), optimizer; logger)
  isvalid = objective(minimizer(result))[2][1] == 0
  return smoothpath(minimizer(result)), isvalid
end

# ---- Images ----

const GRIDCOLOR = :black
const SMOOTHCOLOR = :dodgerblue
const RANDOMCOLOR = :crimson

seconds(time) = "$(round(time, digits = 1)) s"

function drawfield(field, title)
  figure = Figure(; size = (900, 600))
  axis = Axis(
    figure[1, 1];
    title,
    titlesize = 20,
    aspect = DataAspect(),
    limits = (0, field.width, 0, field.height),
  )
  hidedecorations!(axis)
  xs, ys = 0:0.05:field.width, 0:0.05:field.height
  heatmap!(
    axis,
    xs,
    ys,
    [slowness(field, (x, y)) for x in xs, y in ys];
    colormap = :Oranges,
  )
  for rock in field.rocks
    poly!(axis, Makie.Circle(Point2f(rock.center), rock.radius); color = :gray35)
  end
  return figure, axis
end

function drawends(axis, start, goal)
  scatter!(
    axis,
    [Point2f(start), Point2f(goal)];
    color = :white,
    strokewidth = 3,
    markersize = 18,
  )
  text!(axis, Point2f(start); text = "start", offset = (0, -14), align = (:center, :top))
  return text!(
    axis,
    Point2f(goal);
    text = "goal",
    offset = (0, 14),
    align = (:center, :bottom),
  )
end

# The path on the grid, the one that starts from it and the one that starts from random points
function saveimage(filename; field = FIELD, start = START, goal = GOAL)
  _, path = gridpath(field, start, goal)
  smoothed, _ = smooth(field, start, goal, path)
  # the best of 5 attempts, because some of them go through the rocks
  attempts = [smooth(field, start, goal, nothing; seed) for seed = 1:5]
  random = argmin(
    points -> traveltime(field, points),
    [points for (points, isvalid) in attempts if isvalid],
  )

  figure, axis = drawfield(field, "")
  for (points, color, name) in (
    (random, RANDOMCOLOR, "optimizer alone (best of 5)"),
    (path, GRIDCOLOR, "A* on the grid"),
    (smoothed, SMOOTHCOLOR, "optimizer that starts from A*"),
  )
    label = "$name: $(seconds(traveltime(field, points)))"
    lines!(axis, Point2f.(points); color, linewidth = 4, label)
  end
  drawends(axis, start, goal)
  Legend(figure[2, 1], axis; orientation = :horizontal, framevisible = false)
  return save(filename, figure)
end

# First the cells explored by A*, then the path while the optimizer moves it
function saveanimation(filename; field = FIELD, start = START, goal = GOAL, step = 0.5)
  explored = Cell[]
  _, path = gridpath(field, start, goal; step, visit = cell -> push!(explored, cell))
  steps = Vector{Position}[]
  smooth(
    field,
    start,
    goal,
    path;
    logger = state -> push!(steps, curve([start; topoints(minimizer(state)); goal])),
  )

  title = Observable("")
  figure, axis = drawfield(field, title)
  cells = Observable(Point2f[])
  gridline = Observable(Point2f[])
  smoothline = Observable(Point2f[])
  scatter!(axis, cells; color = (:seagreen, 0.6), markersize = 10)
  lines!(axis, gridline; color = GRIDCOLOR, linewidth = 4)
  lines!(axis, smoothline; color = SMOOTHCOLOR, linewidth = 5)
  drawends(axis, start, goal)

  gridtime = seconds(traveltime(field, path))
  searchframes = 40
  # the first iterations change the path more than the last ones
  shown = unique(round.(Int, exp.(range(0, log(length(steps)), 60))))
  pause = 15
  return record(
    figure,
    filename,
    1:(searchframes + pause + length(shown) + 2pause);
    framerate = 15,
  ) do frame
    if frame <= searchframes
      count = length(explored) * frame ÷ searchframes
      cells[] = [Point2f(step .* cell) for cell in explored[1:count]]
      title[] = "A* explores the grid: $count cells"
    elseif frame <= searchframes + pause
      gridline[] = Point2f.(path)
      title[] = "The fastest path on the grid: $gridtime"
    else
      cells[] = Point2f[]
      points = steps[shown[min(frame - searchframes - pause, end)]]
      smoothline[] = Point2f.(points)
      title[] = "The optimizer moves the path: $(seconds(traveltime(field, points)))"
    end
  end
end

# julia --project=examples examples/smoothing.jl
if abspath(PROGRAM_FILE) == @__FILE__
  _, path = gridpath(FIELD, START, GOAL)
  println("A* on the grid: ", seconds(traveltime(FIELD, path)))
  for (name, origin) in (("from A*", path), ("from random points", nothing)), seed = 1:5
    points, isvalid = smooth(FIELD, START, GOAL, origin; seed)
    outcome = isvalid ? seconds(traveltime(FIELD, points)) : "goes through the rocks"
    println("optimizer $name, attempt $seed: $outcome")
  end

  images = joinpath(dirname(@__DIR__), "docs", "src", "examples")
  saveimage(joinpath(images, "smoothing.png"))
  saveanimation(joinpath(images, "smoothing.gif"))
end
