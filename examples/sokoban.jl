# Sokoban
#
# The player pushes boxes in a warehouse until each one is on a goal. A box can only be pushed, one
# at a time, and never pulled, so a wrong push can't be undone: a box in a corner stays there
# forever. Finding these dead ends early matters as much as a good estimate of the pushes.

using AStarSearch

# ---- State representation ----

# A set of squares, one bit for each. Only the squares inside the walls count, up to 128
const Squares = UInt128

single(square) = one(Squares) << (square - 1)

contains(squares::Squares, square) = (squares >> (square - 1)) & 1 == 1

# The squares of a set, from the first one
function each(squares::Squares)
  list = Int[]
  while squares != 0
    push!(list, trailing_zeros(squares) + 1)
    squares &= squares - 1
  end
  return list
end

# Where the player is doesn't matter, only which squares can be reached without pushing: `player` is
# the first one of them, so that the same situation is always the same state
struct Warehouse
  boxes::Squares
  player::UInt8
end

# ---- Levels ----

const DIRECTIONS = "ulrd"
const STEPS = CartesianIndex.([(-1, 0), (0, -1), (0, 1), (1, 0)])
opposite(direction) = 5 - direction

struct Level
  next::Matrix{Int}       # the square next to another one in each direction, 0 if it's a wall
  around::Vector{Squares} # the squares next to each one
  goals::Squares
  pushes::Matrix{Int}     # to bring a box from a square to each goal, or UNREACHABLE
  dead::Squares           # where a box can't reach any goal
  player::Int
  start::Warehouse
end

const UNREACHABLE = 10^6

# The usual text format: # wall, @ player, $ box, . goal, * box on a goal, + player on a goal
function Level(text::AbstractString)
  lines = split(text, r"\r?\n")
  characters = Dict(
    CartesianIndex(i, j) => character for (i, line) in enumerate(lines) for
    (j, character) in enumerate(line)
  )
  players = [place for (place, character) in characters if character in "@+"]
  length(players) == 1 || throw(ArgumentError("expected one player"))

  # number the squares that can be reached if there were no boxes
  isfree(place) = get(characters, place, '#') != '#'
  places = copy(players)
  for place in places, step in STEPS # it grows during the loop
    if isfree(place + step) && !(place + step in places)
      push!(places, place + step)
    end
  end
  length(places) <= 128 || throw(ArgumentError("the level has more than 128 squares"))
  sort!(places)
  numbers = Dict(place => square for (square, place) in enumerate(places))
  next = [get(numbers, place + step, 0) for step in STEPS, place in places]
  around = [
    reduce(|, single.(filter(!=(0), squares)); init = zero(Squares)) for
    squares in eachcol(next)
  ]

  function find(symbols)
    found = [place for (place, character) in characters if character in symbols]
    all(in(places), found) || throw(ArgumentError("a box or a goal can't be reached"))
    return reduce(|, (single(numbers[place]) for place in found); init = zero(Squares))
  end
  boxes, goals = find("\$*"), find(".+*")
  count_ones(boxes) == count_ones(goals) ||
    throw(ArgumentError("the boxes are not as many as the goals"))

  pushes = pushtable(next, goals)
  dead = reduce(
    |,
    (
      single(square) for
      square in eachindex(places) if all(>=(UNREACHABLE), pushes[:, square])
    );
    init = zero(Squares),
  )
  player = numbers[only(players)]
  start = Warehouse(boxes, firstsquare(reachable(around, boxes, player)))
  return Level(next, around, goals, pushes, dead, player, start)
end

# ---- Moves ----

# The squares where the player can go without pushing
function reachable(around, boxes::Squares, player)
  reached = todo = single(player)
  while todo != 0
    square = trailing_zeros(todo) + 1
    todo &= todo - 1
    new = around[square] & ~boxes & ~reached
    reached |= new
    todo |= new
  end
  return reached
end

firstsquare(squares::Squares) = trailing_zeros(squares) + 1

# A move is a push, no matter how many steps the player needs to get there
function pushes(level::Level, state::Warehouse)
  states = Warehouse[]
  reached = reachable(level.around, state.boxes, state.player)
  for box in each(state.boxes), direction = 1:4
    from, to = level.next[opposite(direction), box], level.next[direction, box]
    if from != 0 && to != 0 && contains(reached, from) && !contains(state.boxes, to)
      boxes = state.boxes ⊻ single(box) ⊻ single(to)
      # the player is now where the box was
      push!(states, Warehouse(boxes, firstsquare(reachable(level.around, boxes, box))))
    end
  end
  return states
end

# ---- Heuristics ----

# The pushes to bring a box from each square to each goal, if it was the only one. The search starts
# from the goal and pulls the box, that needs a free square for the player too
function pushtable(next, goals::Squares)
  table = fill(UNREACHABLE, count_ones(goals), size(next, 2))
  for (i, goal) in enumerate(each(goals))
    table[i, goal] = 0
    queue = [goal]
    for square in queue, direction = 1:4 # it grows during the loop
      from = next[direction, square]
      if from != 0 && next[direction, from] != 0 && table[i, from] == UNREACHABLE
        table[i, from] = table[i, square] + 1
        push!(queue, from)
      end
    end
  end
  return table
end

# The simplest dead ends: a box that can't reach any goal, for example in a corner
deadsquares(level::Level, state::Warehouse) = state.boxes & level.dead == 0 ? 0.0 : Inf

# The fewest pushes to bring each box to a different goal, if the boxes could overlap. It's Inf if
# there aren't enough goals, for example with two boxes that can only reach the same one
function matching(level::Level, state::Warehouse)
  state.boxes & level.dead == 0 || return Inf
  boxes = each(state.boxes)
  # the fewest pushes to fill each set of goals, whose bits are the index, with the first boxes
  costs = fill(UNREACHABLE, 1 << length(boxes))
  costs[1] = 0
  for filled = 0:(length(costs) - 2)
    cost = costs[filled + 1]
    cost < UNREACHABLE || continue
    box = boxes[count_ones(filled) + 1]
    for goal in eachindex(boxes)
      with = filled | 1 << (goal - 1)
      if with != filled
        costs[with + 1] = min(costs[with + 1], cost + level.pushes[goal, box])
      end
    end
  end
  return costs[end] < UNREACHABLE ? Float64(costs[end]) : Inf
end

# If a box can never be pushed again without making the level impossible. It must be blocked in both
# axes: by a wall, by dead squares on both sides or by another box that is blocked too. The boxes
# already being checked are in `blocked` and count as walls
function isfrozen(level::Level, boxes::Squares, box, blocked = zero(Squares))
  blocked |= single(box)
  return all(1:2) do direction
    sides = (level.next[direction, box], level.next[opposite(direction), box])
    return any(==(0), sides) ||
           all(side -> contains(level.dead, side), sides) ||
           any(side -> contains(blocked, side), sides) ||
           any(sides) do side
             return contains(boxes, side) && isfrozen(level, boxes, side, blocked)
           end
  end
end

# The matching, and Inf also if a box is frozen out of the goals
function matchingandfrozen(level::Level, state::Warehouse)
  outside = each(state.boxes & ~level.goals)
  return any(box -> isfrozen(level, state.boxes, box), outside) ? Inf :
         matching(level, state)
end

# ---- Solver ----

# Any search function of the package can be used, except `bidirectional_astar`: the player can end
# in different places, so there isn't a single goal to start from
function solvesokoban(
  level::Level;
  heuristic = matchingandfrozen,
  search = astar,
  kwargs...,
)
  return search(
    state -> pushes(level, state),
    level.start,
    Warehouse(level.goals, 0);
    isgoal = (state, goal) -> state.boxes == goal.boxes,
    heuristic = (state, goal) -> heuristic(level, state),
    kwargs...,
  )
end

# The solution in the usual format: a letter for each step of the player, uppercase if it's a push
function steps(level::Level, path)
  text = IOBuffer()
  player = level.player
  for (from, to) in zip(path, path[2:end])
    box, target = only(each(from.boxes & ~to.boxes)), only(each(to.boxes & ~from.boxes))
    direction = findfirst(==(target), level.next[:, box])
    # the walk to the other side of the box is another shortest path
    walk = astar(
      square -> each(level.around[square] & ~from.boxes),
      player,
      level.next[opposite(direction), box],
    )
    for (a, b) in zip(walk.path, walk.path[2:end])
      print(text, DIRECTIONS[findfirst(==(b), level.next[:, a])])
    end
    print(text, uppercase(DIRECTIONS[direction]))
    player = box
  end
  return String(take!(text))
end

# ---- Levels to solve ----

const LEVELS = [
  raw"""
  ##########
  #        #
  # #  .  .#
  #. #   # #
  #  #     #
  #    $$. #
  #*$## $# #
  # @ #    #
  ##########
  """,
  raw"""
  ############
  ###   # ## #
  ##### #    #
  #@#.       #
  #**..#$   ##
  #.*###  #  #
  #  ## $    #
  # $     $ ##
  #         ##
  ############
  """,
  raw"""
  ##########
  #  .     #
  # $.#$ $ #
  #....  $ #
  # #.$##  #
  #  #    ##
  ## #  $$ #
  #    # @ #
  ##########
  """,
]

if abspath(PROGRAM_FILE) == @__FILE__
  for text in LEVELS
    println(text)
    level = Level(text)
    for heuristic in (deadsquares, matching, matchingandfrozen)
      time = @elapsed result = solvesokoban(level; heuristic, timeout = 30)
      println(
        rpad(heuristic, 18),
        result.status == :success ? "$(Int(result.cost)) pushes" : "no solution found",
        ", $(result.closedsetsize) states explored in $(round(time, digits = 2)) s",
      )
      if heuristic == matchingandfrozen
        println(steps(level, result.path), "\n")
      end
    end
  end
end
