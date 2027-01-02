# Pictures of the documentation: the solution of each puzzle, how the algorithms explore a grid, and the
# charts of the speed
#
#   julia --project=examples examples/pictures.jl          # all of them
#   julia --project=examples examples/pictures.jl hanoi    # only some of them

using AStarSearch
using AStarSearchPuzzles
using AStarSearchPuzzles:
  AlignmentPuzzle,
  HanoiPuzzle,
  PancakePuzzle,
  ParkingPuzzle,
  PlanningPuzzle,
  RubikPuzzle,
  SokobanPuzzle
using AStarSearchPuzzles: FifteenPuzzle, TorusPuzzle, TwentyFourPuzzle, start
using CairoMakie
using Random

const IMAGES = joinpath(dirname(@__DIR__), "docs", "src", "examples")
const ASSETS = joinpath(dirname(@__DIR__), "docs", "src", "assets")

const INK = "#191919"
const GRAY = "#666666"
const LIGHTGRAY = "#e7e7e7"
const WALL = "#4d4d4d"
const BLUE = "#257de0"
const ORANGE = "#f47230"
const AQUA = "#00b894"
const YELLOW = "#f2a600"

# ---- Solutions ----

rectangle!(axis, x, y, width, height; kwargs...) =
  poly!(axis, Rect2f(x, y, width, height); kwargs...)

label!(axis, x, y, text; kwargs...) = text!(
  axis,
  x,
  y;
  text = string(text),
  align = (:center, :center),
  font = :bold,
  kwargs...,
)

"""
Save an animation with a frame for each element of `states`, drawn by `draw(axis, state)` in a space of
`width` x `height`, with the origin at the bottom left. The number of moves, or of another `unit`, is
written below.
"""
function animate(
  draw,
  filename,
  states,
  width,
  height;
  pixels = 360,
  framerate = 2,
  unit = "moves",
)
  scale = pixels / max(width, height)
  figure = Figure(; size = (scale * width, scale * height + 50), figure_padding = 8)
  title = Observable("")
  axis = Axis(
    figure[1, 1];
    aspect = DataAspect(),
    limits = (0, width, 0, height),
    xlabel = title,
    xlabelsize = 16,
  )
  hidedecorations!(axis; label = false)
  hidespines!(axis)
  # stop on the first state and on the last one
  wait = ceil(Int, 1.5framerate)
  frames = [fill(1, wait); 2:(length(states) - 1); fill(length(states), 2wait)]
  return record(figure, joinpath(IMAGES, filename), frames; framerate, px_per_unit = 1) do i
    empty!(axis)
    draw(axis, states[i])
    return title[] = "$(i - 1) of $(length(states) - 1) $unit"
  end
end

# A table of numbered tiles, where 0 is the empty cell. The ones in their final place are blue
function drawtiles(axis, table; goal)
  rows, columns = size(table)
  for row = 1:rows, column = 1:columns
    tile = table[row, column]
    tile == 0 && continue
    x, y = column - 1, rows - row
    color = tile == goal[row, column] ? BLUE : ORANGE
    rectangle!(axis, x + 0.04, y + 0.04, 0.92, 0.92; color)
    label!(axis, x + 0.5, y + 0.5, tile; color = :white, fontsize = 110 / rows)
  end
end

function knight()
  puzzle = Knight((0, 0), (20, 13))
  columns, rows = 22, 16
  path = solve(puzzle).path
  # the path until each move, on a part of the chessboard with a margin around it
  steps = [[Point2f(square .+ 1.5) for square in path[1:i]] for i in eachindex(path)]
  final = Point2f(puzzle.goal .+ 1.5)
  return animate("knight.gif", steps, columns, rows; pixels = 560) do axis, squares
    for x = 0:(columns - 1), y = 0:(rows - 1)
      rectangle!(axis, x, y, 1, 1; color = iseven(x + y) ? "#dbe6f2" : "#f7f7f7")
    end
    scatter!(
      axis,
      [final];
      color = :white,
      strokecolor = ORANGE,
      strokewidth = 3,
      markersize = 16,
    )
    lines!(axis, squares; color = BLUE, linewidth = 2)
    scatter!(axis, squares; color = BLUE, markersize = 8)
    return label!(axis, squares[end]..., "♞"; color = INK, fontsize = 30)
  end
end

function puzzle15()
  puzzle = Puzzle15([5 1 3 4; 2 10 6 8; 9 7 0 12; 13 14 11 15])
  table(board) =
    [FifteenPuzzle.PackedBoard.tile(board, 4row + col) for row = 0:3, col = 0:3]
  goal = table(FifteenPuzzle.GOAL)
  return animate("15puzzle.gif", solve(puzzle).path, 4, 4) do axis, board
    return drawtiles(axis, table(board); goal)
  end
end

function puzzle24()
  puzzle = Puzzle24([1 3 5 10 15; 6 8 4 0 9; 7 18 11 13 20; 17 2 21 14 19; 16 12 22 23 24])
  goal = TwentyFourPuzzle.unpack(TwentyFourPuzzle.GOAL)
  path = solve(puzzle).path
  return animate("24puzzle.gif", path, 5, 5; framerate = 4) do axis, board
    return drawtiles(axis, TwentyFourPuzzle.unpack(board); goal)
  end
end

function torus()
  puzzle = Torus(8; rng = Xoshiro(4))
  goal = TorusPuzzle.unpack(TorusPuzzle.GOAL_STATE)
  return animate("torus.gif", solve(puzzle).path, 4, 4; framerate = 1) do axis, board
    return drawtiles(axis, TorusPuzzle.unpack(board); goal)
  end
end

const STICKERS = Dict(
  'U' => "#ffffff",
  'D' => "#ffd500",
  'F' => "#009b48",
  'B' => "#0046ad",
  'R' => "#b71234",
  'L' => "#ff5800",
)

function rubik()
  puzzle = RubiksCube("R U2 F' L D2 B R' U")
  path = solve(puzzle).path
  return animate("rubik.gif", path, 12, 9; pixels = 480, framerate = 1) do axis, cube
    for (row, line) in enumerate(split(sprint(RubikPuzzle.drawcube, cube), "\n"))
      # the stickers are divided by spaces
      for (column, face) in enumerate(line[1:2:end])
        face == ' ' && continue
        color = STICKERS[face]
        rectangle!(axis, column - 1, 9 - row, 1, 1; color, strokewidth = 2)
      end
    end
  end
end

# Shades of the same color, darker for the larger sizes
shades(n) = cgrad(["#9dc8f7", "#0e3d7e"], max(n, 2); categorical = true)

function pancake()
  sizes = [4, 7, 2, 9, 1, 6, 3, 8, 5]
  n = length(sizes)
  path = solve(Pancakes(sizes)).path
  return animate("pancake.gif", path, n + 1, n; framerate = 1) do axis, stack
    for (i, size) in enumerate(PancakePuzzle.unpack(stack))
      x = (n + 1 - size) / 2
      rectangle!(axis, x, n - i + 0.06, size, 0.88; color = shades(n)[size])
      label!(axis, (n + 1) / 2, n - i + 0.5, size; color = :white, fontsize = 18)
    end
  end
end

function hanoi()
  discs = 8
  slot = discs + 1
  path = solve(Hanoi(discs)).path
  return animate("hanoi.gif", path, 4slot, slot; pixels = 720, framerate = 3) do axis, state
    for p = 0:3
      center = slot * (p + 0.5)
      rectangle!(axis, center - 0.1, 0, 0.2, discs + 0.5; color = GRAY)
      pegdiscs = filter(disc -> HanoiPuzzle.peg(state, disc) == p, discs:-1:1)
      for (height, disc) in enumerate(pegdiscs)
        x = center - disc / 2
        rectangle!(axis, x, height - 0.94, disc, 0.88; color = shades(discs)[disc])
      end
    end
  end
end

# The position of the player and of the boxes after each step
function sokobansteps(level, path)
  numbers = Dict(place => square for (square, place) in enumerate(level.places))
  boxes = Set(level.places[SokobanPuzzle.each(level.start.boxes)])
  player = level.places[level.player]
  steps = [(player, copy(boxes))]
  for letter in join(moves(level, path))
    step = SokobanPuzzle.STEPS[findfirst(lowercase(letter), SokobanPuzzle.DIRECTIONS)]
    player += step
    if player in boxes
      delete!(boxes, player)
      push!(boxes, player + step)
    end
    @assert haskey(numbers, player)
    push!(steps, (player, copy(boxes)))
  end
  return steps
end

function sokoban()
  level = Sokoban(SokobanPuzzle.LEVELS[1])
  steps = sokobansteps(level, solve(level).path)
  goals = level.places[SokobanPuzzle.each(level.goals)]
  rows, columns =
    maximum(first.(Tuple.(level.places))) + 1, maximum(last.(Tuple.(level.places))) + 1
  corner(place) = (place[2] - 1, rows - place[1])
  return animate(
    "sokoban.gif",
    steps,
    columns,
    rows;
    framerate = 6,
    unit = "steps",
  ) do axis, (player, boxes)
    rectangle!(axis, 0, 0, columns, rows; color = WALL)
    for place in level.places
      rectangle!(axis, corner(place)..., 1, 1; color = "#f5f1e8")
    end
    for place in goals
      scatter!(axis, Point2f(corner(place) .+ 0.5); color = ORANGE, markersize = 12)
    end
    for place in boxes
      color = place in goals ? AQUA : YELLOW
      rectangle!(axis, (corner(place) .+ 0.1)..., 0.8, 0.8; color, strokewidth = 1.5)
    end
    return scatter!(axis, Point2f(corner(player) .+ 0.5); color = BLUE, markersize = 24)
  end
end

# The towers and the block in the hand, from the facts that are true
function towers(facts)
  below = Dict{String, String}()
  held = nothing
  for fact in facts
    if (m = match(r"^(\d+) on (\w+)$", fact)) !== nothing
      below[m[1]] = m[2]
    elseif (m = match(r"^holding (\d+)$", fact)) !== nothing
      held = m[1]
    end
  end
  return below, held
end

function planning()
  problem = PlanningPuzzle.blocks([[1, 2, 3], [4, 5]], [[5, 1, 4], [3, 2]])
  path = solve(problem).path
  return animate("planning.gif", path, 5, 4.6; framerate = 1) do axis, state
    below, held = towers(PlanningPuzzle.truefacts(problem, state))
    function drawblock(block, x, y)
      rectangle!(axis, x + 0.05, y + 0.03, 0.9, 0.94; color = BLUE)
      return label!(axis, x + 0.5, y + 0.5, block; color = :white, fontsize = 26)
    end
    rectangle!(axis, 0, 0, 5, 0.1; color = WALL)
    for block in keys(below)
      # a tower stays where its first block is, that has a place for itself
      height, base = 0, block
      while below[base] != "table"
        height, base = height + 1, below[base]
      end
      drawblock(block, parse(Int, base) - 1, 0.1 + height)
    end
    return isnothing(held) || drawblock(held, 2, 3.5)
  end
end

# The beginning of an alignment, where the columns with the same residue in all the rows are darker
function alignment(; width = 60)
  proteins = AlignmentPuzzle.GLOBINS[1:4]
  problem = Alignment(last.(proteins))
  lines = AlignmentPuzzle.rows(problem, solve(problem).path)
  figure = Figure(; size = (1100, 130), figure_padding = 8)
  axis = Axis(figure[1, 1]; limits = (-8, width, 0, 4))
  hidedecorations!(axis)
  hidespines!(axis)
  for column = 1:width
    residues = [line[column] for line in lines]
    for (row, residue) in enumerate(residues)
      residue == '-' && continue
      same = count(==(residue), residues)
      color = ("#f3f3f3", "#cce3fd", "#6aabf1", "#1757ac")[same]
      rectangle!(
        axis,
        column - 1,
        4 - row,
        1,
        1;
        color,
        strokewidth = 1,
        strokecolor = :white,
      )
      ink = same == 4 ? :white : INK
      label!(axis, column - 0.5, 4.5 - row, residue; color = ink, fontsize = 13)
    end
  end
  for (row, (name, _)) in enumerate(proteins)
    text!(axis, -7.8, 4.5 - row; text = name, align = (:left, :center), fontsize = 13)
  end
  return save(joinpath(IMAGES, "alignment.png"), figure; px_per_unit = 2)
end

# ---- How the algorithms explore ----

# A field with some walls, where a place is its column and its row
function field(columns, rows)
  walls = falses(columns, rows)
  # a dead end in front of the goal
  walls[34, 8:25] .= true
  walls[22:34, 8] .= true
  walls[22:34, 25] .= true
  walls[14, 1:14] .= true
  walls[44, 18:rows] .= true
  return walls
end

function searches(; framerate = 15)
  columns, rows = 56, 32
  walls = field(columns, rows)
  from, to = (5, 16), (51, 17)
  distance((x1, y1), (x2, y2)) = abs(x1 - x2) + abs(y1 - y2)
  function neighbours((x, y))
    around = [(x + 1, y), (x, y + 1), (x, y - 1), (x - 1, y)]
    return filter(place -> checkbounds(Bool, walls, place...) && !walls[place...], around)
  end
  panels = [
    ("breadthfirst, no heuristic", breadthfirst, (;)),
    ("bidirectional_astar", bidirectional_astar, (;)),
    ("astar", astar, (;)),
    ("astar, weight = 2", astar, (; weight = 2)),
  ]

  figure = Figure(; size = (900, 590), figure_padding = 10)
  drawings = map(enumerate(panels)) do (i, (name, search, kwargs))
    explored = Point2f[]
    function visit(place)
      push!(explored, place)
      return neighbours(place)
    end
    result = search(visit, from, to; heuristic = distance, kwargs...)
    title = Observable("")
    axis = Axis(
      figure[fldmod1(i, 2)...];
      title,
      titlesize = 17,
      aspect = DataAspect(),
      limits = (0.5, columns + 0.5, 0.5, rows + 0.5),
    )
    hidedecorations!(axis)
    cells, colors, line =
      Observable(Point2f[]), Observable(Float64[]), Observable(Point2f[])
    square = (; marker = Rect, markersize = 1, markerspace = :data)
    scatter!(
      axis,
      cells;
      color = colors,
      colorrange = (0, 1),
      colormap = ["#b6d5f8", BLUE],
      square...,
    )
    scatter!(axis, [Point2f(Tuple(i)) for i in findall(walls)]; color = WALL, square...)
    lines!(axis, line; color = ORANGE, linewidth = 4)
    scatter!(
      axis,
      [Point2f(from), Point2f(to)];
      color = :white,
      strokewidth = 3,
      markersize = 13,
    )
    return (; name, result, explored, title, cells, colors, line)
  end

  # every search expands the same states in each frame, so the best ones end before
  longest = maximum(drawing -> length(drawing.explored), drawings)
  frames = 60
  return record(
    figure,
    joinpath(ASSETS, "searches.gif"),
    1:(frames + 3framerate);
    framerate,
    px_per_unit = 1,
  ) do frame
    shown = ceil(Int, longest * min(frame / frames, 1))
    for (; name, result, explored, title, cells, colors, line) in drawings
      count = min(shown, length(explored))
      if count > length(cells[])
        colors.val = (1:count) ./ length(explored)
        cells[] = explored[1:count]
        notify(colors)
      end
      if count == length(explored)
        line[] = Point2f.(result.path)
        title[] = "$name: $count states, $(result.cost) moves"
      else
        title[] = "$name: $count states"
      end
    end
  end
end

# ---- Parking ----

# The positions between two states, with the last one
function carposes(a, b; frames)
  distance = ParkingPuzzle.STEP * b.gear
  steering = argmin(ParkingPuzzle.STEERING) do steering
    next = ParkingPuzzle.drive(a, steering, distance)
    return hypot(next.x - b.x, next.y - b.y)
  end
  return [ParkingPuzzle.drive(a, steering, distance * i / frames) for i = 1:frames]
end

carpolygon(box) = Point2f.(collect(ParkingPuzzle.corners(box)))

"""
Save an animation of the solution of a puzzle, with the states that the search explored. The path is blue
where the car goes forwards and orange where it goes backwards.
"""
function animateparking(filename, puzzle; frames = 3, pixels = 30, kwargs...)
  # where the rear axle was, in squares of 20 cm
  explored = Set{Point2f}()
  function search(neighbours, args...; kwargs...)
    return astar(args...; kwargs...) do pose
      push!(explored, 0.2f0 * floor.(Point2f(pose.x, pose.y) / 0.2f0) .+ 0.1f0)
      return neighbours(pose)
    end
  end
  path = solve(puzzle, search; kwargs...).path
  poses = [path[1]; [carposes(a, b; frames) for (a, b) in zip(path, path[2:end])]...]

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
    poly!(axis, carpolygon(box); color = "#8c8c8c")
  end
  parked = carpolygon(ParkingPuzzle.carbox(puzzle.goal))
  poly!(axis, parked; color = :transparent, strokecolor = INK, strokewidth = 2)

  car = Observable(carpolygon(ParkingPuzzle.carbox(path[1])))
  front = Observable(Point2f[])
  forward, backward = Observable(Point2f[]), Observable(Point2f[])
  lines!(axis, forward; color = BLUE, linewidth = 3)
  lines!(axis, backward; color = ORANGE, linewidth = 3)
  poly!(axis, car; color = (INK, 0.75))
  lines!(axis, front; color = :white, linewidth = 4)

  wait = 12
  steps = [fill(1, wait); 2:(length(poses) - 1); fill(length(poses), 2wait)]
  return record(
    figure,
    joinpath(IMAGES, filename),
    steps;
    framerate = 15,
    px_per_unit = 1,
  ) do i
    box = carpolygon(ParkingPuzzle.carbox(poses[i]))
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

function parking()
  animateparking("parking.gif", ParkingPuzzle.street(; bin = 0.125); weight = 2)
  return animateparking("garage.gif", ParkingPuzzle.garage())
end

# ---- Speed ----

# States expanded in a second by `astar`, and by `parallel_idastar` with 4 threads, measured by
# benchmark/speed.jl. These are the same numbers as the table in docs/src/speed.md
const SPEEDS = [
  ("Maze", 2.8e6, 2.0e6),
  ("Knight", 1.6e6, 7.0e6),
  ("15 puzzle", 1.4e6, 18e6),
  ("Hanoi", 1.0e6, 8.1e6),
  ("24 puzzle", 590e3, 3.0e6),
  ("Pancakes", 390e3, 8.6e6),
  ("Rover", 320e3, 830e3),
  ("Torus puzzle", 260e3, 2.2e6),
  ("Rubik's Cube", 170e3, 2.0e6),
  ("Sokoban", 130e3, 200e3),
  ("Parking", 110e3, 300e3),
  ("Sequence alignment", 33e3, 190e3),
  ("Planning", 2.7e3, 4.0e3),
]

chartaxis(position; kwargs...) = Axis(
  position;
  titlealign = :left,
  titlesize = 17,
  xgridcolor = LIGHTGRAY,
  ygridcolor = LIGHTGRAY,
  xlabelcolor = GRAY,
  ylabelcolor = GRAY,
  xticklabelcolor = GRAY,
  topspinevisible = false,
  rightspinevisible = false,
  kwargs...,
)

function speed()
  names, one, four = first.(SPEEDS), getindex.(SPEEDS, 2), last.(SPEEDS)
  ys = length(SPEEDS):-1:1
  figure = Figure(; size = (800, 440))
  axis = chartaxis(
    figure[1, 1];
    title = "States expanded in a second",
    xscale = log10,
    xticks = (
      [1e3, 1e4, 1e5, 1e6, 1e7],
      ["1,000", "10,000", "100,000", "1 million", "10 million"],
    ),
    yticks = (ys, names),
    ygridvisible = false,
    leftspinevisible = false,
    yticksvisible = false,
    limits = (1e3, 3e7, 0.4, length(SPEEDS) + 0.6),
  )
  rangebars!(axis, ys, one, four; direction = :x, color = "#c2c2c2", linewidth = 2)
  dot = (; markersize = 14, strokecolor = :white, strokewidth = 2)
  scatter!(axis, one, ys; color = BLUE, label = "astar", dot...)
  scatter!(axis, four, ys; color = ORANGE, label = "parallel_idastar, 4 threads", dot...)
  Legend(figure[2, 1], axis; orientation = :horizontal, framevisible = false)
  return save(joinpath(ASSETS, "speed.png"), figure; px_per_unit = 2)
end

# Seconds to solve the boards of docs/src/comparison.md, without the ones that took more than 30
const MOVES = [20, 30, 40, 42, 44, 46, 52, 56, 62]
const COMPARISON = [
  (
    "AStarSearch.jl",
    BLUE,
    [16e-6, 42e-6, 3.67e-3, 27.6e-3, 78.1e-3, 61.8e-3, 0.472, 1.2, 3.8],
  ),
  ("ngraph.path (Node)", ORANGE, [78e-6, 555e-6, 69.7e-3, 0.301, 1.0, 1.2, 3.1, 14.7]),
  ("a-star (Node)", AQUA, [139e-6, 1.9e-3, 0.874, 17.0]),
  ("astar (Python)", YELLOW, [366e-6, 3.86e-3, 1.3, 4.2, 23.9, 6.4]),
]

function comparison()
  figure = Figure(; size = (800, 440))
  axis = chartaxis(
    figure[1, 1];
    title = "Time to solve a 15 puzzle",
    xlabel = "Moves of the best solution",
    yscale = log10,
    yticks = (
      [1e-5, 1e-4, 1e-3, 1e-2, 0.1, 1, 10],
      ["10 µs", "100 µs", "1 ms", "10 ms", "0.1 s", "1 s", "10 s"],
    ),
    yticklabelcolor = GRAY,
    xticks = 20:10:60,
    xgridvisible = false,
    limits = (18, 64, 8e-6, 120),
  )
  hlines!(axis, 30; color = GRAY, linestyle = :dash, linewidth = 1.5)
  text!(
    axis,
    18.5,
    30;
    text = "timeout, 30 s",
    color = GRAY,
    fontsize = 13,
    offset = (0, 3),
  )
  for (name, color, times) in COMPARISON
    moves = MOVES[1:length(times)]
    scatterlines!(
      axis,
      moves,
      times;
      color,
      label = name,
      linewidth = 2,
      markersize = 11,
      strokecolor = :white,
      strokewidth = 1.5,
    )
  end
  Legend(figure[2, 1], axis; orientation = :horizontal, framevisible = false)
  return save(joinpath(IMAGES, "comparison.png"), figure; px_per_unit = 2)
end

# ---- Main ----

const PICTURES = Dict(
  "knight" => knight,
  "15puzzle" => puzzle15,
  "24puzzle" => puzzle24,
  "torus" => torus,
  "rubik" => rubik,
  "pancake" => pancake,
  "hanoi" => hanoi,
  "sokoban" => sokoban,
  "parking" => parking,
  "planning" => planning,
  "alignment" => alignment,
  "searches" => searches,
  "speed" => speed,
  "comparison" => comparison,
)

if abspath(PROGRAM_FILE) == @__FILE__
  for name in (isempty(ARGS) ? sort!(collect(keys(PICTURES))) : ARGS)
    println(name)
    PICTURES[name]()
  end
end
