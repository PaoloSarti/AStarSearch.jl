# Planning
#
# A planner solves any problem that is described by facts, such as "block 1 is on the table", and by
# actions, such as "pick up block 1", that need some facts and change others. The plan is the
# cheapest sequence of actions that makes all the facts of the goal true.
#
# There is nothing about a specific problem in the search. The heuristic too, called LM-cut, is
# computed from the actions. There are three classic problems at the end: blocks, packages to
# deliver and a robot with two grippers.

module PlanningPuzzle

using Random
import ..AStarSearchPuzzles: Puzzle
import ..AStarSearchPuzzles: goal, heuristic, moves, neighbours, options, showstate, start

# ---- Problems ----

# The facts are strings, only to describe the problem
struct Action
  name::String
  needs::Vector{String}
  adds::Vector{String}
  removes::Vector{String}
  cost::Int
end

Action(name, needs, adds, removes; cost = 1) = Action(name, needs, adds, removes, cost)

# ---- State representation ----

# A state is the set of the facts that are true, one bit each. The last bit is only for the
# heuristic, so there can be up to 127 facts
const Facts = UInt128

const MAXFACTS = 127

factbit(fact) = one(Facts) << (fact - 1)

hasfacts(facts::Facts, others::Facts) = facts & others == others

# An action where the sets of facts are bits too
struct PackedAction
  name::String
  needs::Facts
  adds::Facts
  removes::Facts
  cost::Int
end

"""
    Planning(actions, start, goal)

A problem described by up to 127 facts, that are strings such as `"block 1 is on the table"`. The
solution is the cheapest sequence of actions that makes all the facts of `goal` true, from the ones of
`start`. Each action is an `AStarSearchPuzzles.PlanningPuzzle.Action(name, needs, adds, removes; cost = 1)`,
with the facts that it needs, and the ones that become true and false.

There are functions for some classic problems in `AStarSearchPuzzles.PlanningPuzzle`:

  - `blocks(start, goal)`: move the blocks of some towers to build others. Each tower is an array of
    numbers, from the block on the table. `random_towers(blocks)` makes some
  - `logistics(cities, packages; flightcost = 5)`: deliver packages by truck and by plane. A package
    is a pair such as `"office 1" => "airport 2"`, and `random_packages(cities, count)` makes some
  - `gripper(balls)`: a robot with two hands brings some balls to another room

A state is a `UInt128` with a bit for each fact, and it is displayed as the list of the ones that are
true. The heuristic, LM-cut, is computed from the actions. A move is the name of an action.

The goal isn't a complete state, so `bidirectional_astar` can't be used.

```julia
using AStarSearchPuzzles.PlanningPuzzle: blocks

puzzle = blocks([[1, 2, 3], [4, 5]], [[5, 1, 4], [3, 2]])
moves(puzzle, solve(puzzle).path)
```
"""
struct Planning <: Puzzle
  facts::Vector{String}
  actions::Vector{PackedAction}
  start::Facts
  goal::Facts
end

# The goal only has the facts that matter, the others can be either true or false
function Planning(actions, start, goal)
  isempty(goal) && throw(ArgumentError("the goal has to contain at least a fact"))
  used = [[a.needs; a.adds; a.removes] for a in actions]
  facts = unique([start; goal; reduce(vcat, used; init = String[])])
  length(facts) <= MAXFACTS ||
    throw(ArgumentError("$(length(facts)) facts, but there can only be $MAXFACTS"))
  numbers = Dict(fact => i for (i, fact) in enumerate(facts))
  pack(names) = reduce(|, (factbit(numbers[name]) for name in names); init = zero(Facts))
  packed = map(actions) do a
    isempty(a.needs) && throw(ArgumentError("\"$(a.name)\" has to need at least a fact"))
    return PackedAction(a.name, pack(a.needs), pack(a.adds), pack(a.removes), a.cost)
  end
  return Planning(facts, packed, pack(start), pack(goal))
end

truefacts(problem::Planning, state::Facts) =
  [fact for (i, fact) in enumerate(problem.facts) if state & factbit(i) != 0]

# ---- Moves ----

applyaction(action, state::Facts) = (state & ~action.removes) | action.adds

nextfacts(problem, state) = [
  applyaction(action, state) for action in problem.actions if hasfacts(state, action.needs)
]

# The cheapest action that goes from a state to another
function findaction(problem, from, to)
  best = nothing
  for action in problem.actions
    if hasfacts(from, action.needs) &&
       applyaction(action, from) == to &&
       (isnothing(best) || action.cost < best.cost)
      best = action
    end
  end
  return best
end

# ---- Heuristic ----

# Imagine that the actions never remove facts: the plan can only get cheaper. The best plan of this
# easier problem would still take too long to find, but it is possible to find groups of actions,
# called landmarks, such that every plan has to use at least one action of the group. If no cost
# is counted twice, the sum of the cheapest action of each group is optimistic.
struct LMCut
  # the facts that each action needs, as numbers
  needs::Vector{Vector{Int}}
  adds::Vector{Facts}
  costs::Vector{Int}
end

# The whole goal becomes a single fact, added by an action that costs nothing
const GOALFACT = MAXFACTS + 1

function LMCut(problem::Planning)
  numbers(facts) = [fact for fact = 1:MAXFACTS if facts & factbit(fact) != 0]
  return LMCut(
    [[numbers(action.needs) for action in problem.actions]; [numbers(problem.goal)]],
    [[action.adds for action in problem.actions]; factbit(GOALFACT)],
    [[action.cost for action in problem.actions]; 0],
  )
end

const UNREACHED = typemax(Int) ÷ 2

# For each fact, a cost to make it true that is never too high: an action has to wait for its most
# expensive fact, and the other ones are considered free.
# It also returns that fact for each action, or 0 if the action can't be used
function factcosts(heuristic::LMCut, state, actioncosts)
  costs = [state & factbit(fact) != 0 ? 0 : UNREACHED for fact = 1:GOALFACT]
  hardest = zeros(Int, length(actioncosts))
  changed = true
  while changed
    changed = false
    for (i, needs) in enumerate(heuristic.needs)
      hard = first(needs)
      for fact in needs
        costs[fact] > costs[hard] && (hard = fact)
      end
      costs[hard] == UNREACHED && continue
      hardest[i] = hard
      cost = costs[hard] + actioncosts[i]
      adds = heuristic.adds[i]
      while adds != 0
        fact = trailing_zeros(adds) + 1
        adds &= adds - 1 # remove the lowest bit
        if cost < costs[fact]
          costs[fact] = cost
          changed = true
        end
      end
    end
  end
  return costs, hardest
end

# The facts that already lead to the goal for free, looking only at the hardest fact of each action
function factsneargoal(heuristic::LMCut, actioncosts, hardest)
  near, previous = factbit(GOALFACT), zero(Facts)
  while near != previous
    previous = near
    for (i, adds) in enumerate(heuristic.adds)
      if hardest[i] != 0 && actioncosts[i] == 0 && adds & near != 0
        near |= factbit(hardest[i])
      end
    end
  end
  return near
end

# The facts that can become true before the ones near the goal
function factsbefore(heuristic::LMCut, state, near, hardest)
  reached, previous = state, zero(Facts)
  while reached != previous
    previous = reached
    for (i, adds) in enumerate(heuristic.adds)
      if hardest[i] != 0 && reached & factbit(hardest[i]) != 0 && adds & near == 0
        reached |= adds
      end
    end
  end
  return reached
end

# The actions that go from the first facts to the ones near the goal: every plan needs one of them
function landmark(heuristic::LMCut, state, actioncosts, hardest)
  near = factsneargoal(heuristic, actioncosts, hardest)
  before = factsbefore(heuristic, state, near, hardest)
  return [
    i for (i, adds) in enumerate(heuristic.adds) if
    hardest[i] != 0 && before & factbit(hardest[i]) != 0 && adds & near != 0
  ]
end

# The goal is always the one of the problem
function (heuristic::LMCut)(state::Facts, goal = nothing)
  actioncosts = copy(heuristic.costs)
  total = 0.0
  while true
    costs, hardest = factcosts(heuristic, state, actioncosts)
    # some facts can't become true even if nothing is ever removed
    costs[GOALFACT] == UNREACHED && return Inf
    costs[GOALFACT] == 0 && return total
    group = landmark(heuristic, state, actioncosts, hardest)
    cheapest = minimum(i -> actioncosts[i], group)
    total += cheapest
    # this part of the costs is already counted
    for i in group
      actioncosts[i] -= cheapest
    end
  end
end

# ---- Puzzle ----

start(problem::Planning) = problem.start
goal(problem::Planning) = problem.goal
neighbours(problem::Planning, state) = nextfacts(problem, state)
heuristic(problem::Planning) = LMCut(problem)

# LM-cut isn't consistent, so to be sure to find the best plan the states have to be visited again
# when there is a cheaper way to reach them
options(problem::Planning) = (;
  cost = (from, to) -> findaction(problem, from, to).cost,
  isgoal = hasfacts,
  reopen_closedset = true,
)

# The names of the actions
moves(problem::Planning, path) =
  [findaction(problem, from, to).name for (from, to) in zip(path, path[2:end])]

showstate(io::IO, problem::Planning, state) =
  print(io, join(truefacts(problem, state), "\n"))

# ---- Blocks ----

# Blocks numbered from 1 are in towers on a table, and have to be moved one at a time to build
# others. Each tower is an array, that starts from the block on the table
function blocks(start, goal)
  numbers = sort(reduce(vcat, start))
  sort(reduce(vcat, goal)) == numbers || throw(ArgumentError("the blocks aren't the same"))
  actions = Action[]
  for a in numbers
    push!(
      actions,
      Action(
        "pick up $a",
        ["$a on table", "$a is clear", "hand is empty"],
        ["holding $a"],
        ["$a on table", "$a is clear", "hand is empty"],
      ),
      Action(
        "put $a on the table",
        ["holding $a"],
        ["$a on table", "$a is clear", "hand is empty"],
        ["holding $a"],
      ),
    )
    for b in numbers
      a == b && continue
      push!(
        actions,
        Action(
          "take $a from $b",
          ["$a on $b", "$a is clear", "hand is empty"],
          ["holding $a", "$b is clear"],
          ["$a on $b", "$a is clear", "hand is empty"],
        ),
        Action(
          "put $a on $b",
          ["holding $a", "$b is clear"],
          ["$a on $b", "$a is clear", "hand is empty"],
          ["holding $a", "$b is clear"],
        ),
      )
    end
  end
  positions(towers) = [
    "$block on $(i == 1 ? "table" : tower[i - 1])" for tower in towers for
    (i, block) in enumerate(tower)
  ]
  free = ["$(last(tower)) is clear" for tower in start]
  return Planning(actions, [positions(start); free; "hand is empty"], positions(goal))
end

function random_towers(n; rng = Random.default_rng())
  towers = Vector{Int}[]
  for block in randperm(rng, n)
    if isempty(towers) || rand(rng) < 0.35
      push!(towers, [block])
    else
      push!(last(towers), block)
    end
  end
  return towers
end

# ---- Logistics ----

# Packages to deliver to other cities. Each city has an airport and an office, and a truck that goes
# from one to the other. A plane goes from an airport to another, and a flight costs more.
# Each package is a pair with the initial and the final place, for example "office 1" => "airport 2"
function logistics(cities, packages; flightcost = 5)
  airports = ["airport $city" for city = 1:cities]
  vehicles = [
    [("truck $city", ["airport $city", "office $city"], 1) for city = 1:cities]
    ("plane", airports, flightcost)
  ]
  actions = Action[]
  for (vehicle, places, cost) in vehicles, place in places
    for other in places
      other == place && continue
      push!(
        actions,
        Action(
          "move $vehicle to $other",
          ["$vehicle at $place"],
          ["$vehicle at $other"],
          ["$vehicle at $place"];
          cost,
        ),
      )
    end
    for package in eachindex(packages)
      outside, inside = "package $package at $place", "package $package in $vehicle"
      push!(
        actions,
        Action(
          "load package $package in $vehicle",
          [outside, "$vehicle at $place"],
          [inside],
          [outside],
        ),
        Action(
          "unload package $package at $place",
          [inside, "$vehicle at $place"],
          [outside],
          [inside],
        ),
      )
    end
  end
  start = ["$vehicle at $(first(places))" for (vehicle, places, _) in vehicles]
  return Planning(
    actions,
    [start; ["package $i at $from" for (i, (from, _)) in enumerate(packages)]],
    ["package $i at $to" for (i, (_, to)) in enumerate(packages)],
  )
end

function random_packages(cities, n; rng = Random.default_rng())
  place() = "$(rand(rng, ("airport", "office"))) $(rand(rng, 1:cities))"
  return [place() => place() for _ = 1:n]
end

# ---- Gripper ----

# A robot with two hands brings all the balls from room 1 to room 2
function gripper(balls)
  actions = [
    Action("go to room $to", ["robot in $from"], ["robot in $to"], ["robot in $from"]) for
    (from, to) in ((1, 2), (2, 1))
  ]
  for ball = 1:balls, room = 1:2, hand in ("left", "right")
    down, up = "ball $ball in $room", "ball $ball in $hand hand"
    empty, robot = "$hand hand is empty", "robot in $room"
    push!(
      actions,
      Action("pick up ball $ball ($hand)", [down, empty, robot], [up], [down, empty]),
      Action("put down ball $ball ($hand)", [up, robot], [down, empty], [up]),
    )
  end
  return Planning(
    actions,
    [
      ["ball $ball in 1" for ball = 1:balls]
      ["robot in 1", "left hand is empty", "right hand is empty"]
    ],
    ["ball $ball in 2" for ball = 1:balls],
  )
end

# All the balls are the same, so it only matters how many there are in each room and hand. Used as
# the `key` of the search, all the states with the same numbers count as one
function ballcounts(problem::Planning)
  select(suffix) = reduce(
    |,
    factbit(i) for (i, fact) in enumerate(problem.facts) if
    startswith(fact, "ball") && endswith(fact, suffix);
    init = zero(Facts),
  )
  places = map(select, ("in 1", "in 2", "left hand", "right hand"))
  others = ~reduce(|, places)
  return state -> (map(balls -> count_ones(state & balls), places), state & others)
end

end # module
