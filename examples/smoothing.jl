# Smooth path of a rover, from the one on the grid
#
# The field and the search on the grid are in AStarSearchPuzzles, as `Rover`. There are two ways to reduce
# the travel time of its path: more launches of A* on finer grids, each one only around the previous path,
# and the optimizers of Metaheuristics.jl, that move the points of the path. They need a good start, that
# is the path found by A*.

using AStarSearch
using AStarSearchPuzzles
using AStarSearchPuzzles.RoverPuzzle: Cell, FIELD, GOAL, Position, START
using AStarSearchPuzzles.RoverPuzzle:
  curve, depth, positions, slowness, traveltime, waypoints
using CairoMakie
using Metaheuristics
using Random

# The search on the grid. `visit` is called with each cell that it explores
function gridpath(field, start, goal; step = 0.5, visit = cell -> nothing)
  puzzle = Rover(field, start, goal; step)
  function search(neighbours, args...; kwargs...)
    return astar(args...; kwargs...) do cell
      visit(cell)
      return neighbours(cell)
    end
  end
  return positions(puzzle, solve(puzzle, search).path)
end

# ---- More launches ----

# Each launch halves the step, and its moves reach more points, so they have more directions. Returns the
# puzzle and the result of each launch
function launches(puzzle = Rover(); reaches = (3, 4, 5, 5))
  steps = [(puzzle, solve(puzzle))]
  for reach in reaches
    previous, result = steps[end]
    puzzle = Rover(previous, result.path; reach)
    push!(steps, (puzzle, solve(puzzle)))
  end
  return steps
end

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
const CORRIDORCOLOR = (:seagreen, 0.35)

seconds(time) = "$(round(time, digits = 1)) s"
milliseconds(
  time,
) = "$(time < 0.01 ? round(1000time, digits = 1) : round(Int, 1000time)) ms"

# How long a function takes, without the time to compile it. The median of more runs, because the
# garbage collector can slow down some of them
function runtime(f; runs = 21)
  f()
  return sort([@elapsed(f()) for _ = 1:runs])[(runs + 1) ÷ 2]
end

function drawfield(position, field, title)
  axis = Axis(
    position;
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
  return axis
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
  path = gridpath(field, start, goal)
  smoothed, _ = smooth(field, start, goal, path)
  # the best of 5 attempts, because some of them go through the rocks
  attempts = [smooth(field, start, goal, nothing; seed) for seed = 1:5]
  random = argmin(
    points -> traveltime(field, points),
    [points for (points, isvalid) in attempts if isvalid],
  )

  figure = Figure(; size = (900, 600))
  axis = drawfield(figure[1, 1], field, "")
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

# Some of the launches, with the points where each of them can go
function savelaunches(filename; shown = (1, 2, 5))
  steps = launches()
  figure = Figure(; size = (900, 560 * length(shown)))
  for (row, i) in enumerate(shown)
    puzzle, result = steps[i]
    distance = round(100puzzle.step; digits = 1)
    count = length(puzzle.directions)
    title = "Launch $i, a point every $distance cm, $count directions: $(seconds(result.cost))"
    axis = drawfield(figure[row, 1], puzzle.field, title)
    if !isnothing(puzzle.cells)
      points = [Point2f(puzzle.step .* cell) for cell in puzzle.cells]
      scatter!(
        axis,
        points;
        color = CORRIDORCOLOR,
        marker = Rect,
        markersize = puzzle.step,
        markerspace = :data,
      )
    end
    path = Point2f.(positions(puzzle, result.path))
    lines!(axis, path; color = SMOOTHCOLOR, linewidth = 4)
    drawends(axis, path[1], path[end])
  end
  return save(filename, figure)
end

# First the cells explored by A*, then the path while the optimizer moves it, with the time that each
# of them takes to run
function saveanimation(filename; field = FIELD, start = START, goal = GOAL, step = 0.5)
  explored = Cell[]
  path = gridpath(field, start, goal; step, visit = cell -> push!(explored, cell))
  searchtime = runtime(() -> gridpath(field, start, goal; step))

  # the path at each iteration, and the time since the optimizer started
  steps = Tuple{Vector{Position}, Float64}[]
  smooth(field, start, goal, path) # to compile it
  starttime = time()
  function logger(state)
    points = curve([start; topoints(minimizer(state)); goal])
    return push!(steps, (points, time() - starttime))
  end
  smooth(field, start, goal, path; logger)

  title = Observable("")
  figure = Figure(; size = (900, 600))
  axis = drawfield(figure[1, 1], field, title)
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
      title[] = "Path on the grid: $gridtime of travel, found in $(milliseconds(searchtime))"
    else
      cells[] = Point2f[]
      points, elapsed = steps[shown[min(frame - searchframes - pause, end)]]
      smoothline[] = Point2f.(points)
      title[] = "Optimizer: $(seconds(traveltime(field, points))) of travel, after $(milliseconds(elapsed))"
    end
  end
end

# julia --project=examples examples/smoothing.jl
if abspath(PROGRAM_FILE) == @__FILE__
  path = gridpath(FIELD, START, GOAL)
  println("A* on the grid: ", seconds(traveltime(FIELD, path)))
  println("run time of A*: ", milliseconds(runtime(() -> gridpath(FIELD, START, GOAL))))
  for (puzzle, result) in launches()
    println(
      "launch every $(100puzzle.step) cm: $(round(result.cost; digits = 2)) s, ",
      "$(result.closedsetsize) cells explored",
    )
  end
  println("run time of all the launches: ", milliseconds(runtime(launches)))
  smoothtime = runtime(() -> smooth(FIELD, START, GOAL, path); runs = 5)
  println("run time of the optimizer: ", seconds(smoothtime))
  for (name, origin) in (("from A*", path), ("from random points", nothing)), seed = 1:5
    points, isvalid = smooth(FIELD, START, GOAL, origin; seed)
    outcome = isvalid ? seconds(traveltime(FIELD, points)) : "goes through the rocks"
    println("optimizer $name, attempt $seed: $outcome")
  end

  images = joinpath(dirname(@__DIR__), "docs", "src", "examples")
  saveimage(joinpath(images, "smoothing.png"))
  savelaunches(joinpath(images, "launches.png"))
  saveanimation(joinpath(images, "smoothing.gif"))
end
