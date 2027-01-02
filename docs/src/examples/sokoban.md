# Sokoban Example

The player pushes boxes in a warehouse until each one is on a goal. A box can only be pushed, one at a time, and never pulled, so a wrong push can't be undone: a box in a corner stays there forever, and the level becomes impossible. In the other puzzles of these examples every state can still reach the goal. Here most of the work is to find out early which ones can't.

![The solution of the first level of this page: the boxes become green on a goal](./sokoban.gif)

!!! tip "Speed"
    `astar` expands about 130,000 states per second: it solves the third level of this page after 74,222 of them, in 0.6 s. `parallel_astar` expands about 240,000 per second with 4 threads. See [Speed](../speed.md) for the computer and the other puzzles.

The example looks for the solution with the fewest pushes, no matter how many steps the player walks. This puzzle is in the [puzzles package](../puzzles.md), as `Sokoban`. The complete code can be found in [`sokoban.jl`](https://github.com/PaoloSarti/AStarSearch.jl/blob/main/lib/AStarSearchPuzzles/src/sokoban.jl). It reads the usual text format, so you can try it on other levels:

```
##########
#        #
# #  .  .#
#. #   # #
#  #     #
#    $$. #
#*$## $# #
# @ #    #
##########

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

##########
#  .     #
# $.#$ $ #
#....  $ #
# #.$##  #
#  #    ##
## #  $$ #
#    # @ #
##########
```

`#` is a wall, `@` the player, `$` a box and `.` a goal. A box already on a goal is `*`, and the player on a goal is `+`.

## State Representation

The squares inside the walls are numbered, up to 128, so the boxes are the bits of an integer. The walls and the goals never change, so they aren't in the state.

Where the player is exactly doesn't matter, only which squares can be reached without pushing. All the positions that can reach each other are the same state, that keeps only the first one:

```julia
# A set of squares, one bit for each. Only the squares inside the walls count, up to 128
const Squares = UInt128

single(square) = one(Squares) << (square - 1)

contains(squares::Squares, square) = (squares >> (square - 1)) & 1 == 1
```

```julia
# Where the player is doesn't matter, only which squares can be reached without pushing: `player` is
# the first one of them, so that the same situation is always the same state
struct Warehouse
  boxes::Squares
  player::UInt8
end
```

## Moves

Each move is a push, so all of them cost 1. First find where the player can go, then try to push each box in the four directions. `level.around` has the squares next to each one, and `level.next` the one in each direction, or 0 if it's a wall:

```julia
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
function neighbours(level::Sokoban, state::Warehouse)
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
```

The goal is a condition, because the player can end anywhere:

```julia
start(level::Sokoban) = level.start
goal(level::Sokoban) = Warehouse(level.goals, 0)
options(::Sokoban) = (; isgoal = (state, goal) -> state.boxes == goal.boxes)
```

## Heuristic

### Dead Squares

From some squares a box can't reach any goal, even if it is alone: the corners, but also all the squares along a wall without goals. To find them, start from each goal and pull a box in all the possible ways. This also gives the number of pushes from each square to each goal:

```julia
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
```

The heuristic returns `Inf` for the states that can't reach the goal, and A\* [ignores them](@ref "Dead Ends"):

```julia
# The simplest dead ends: a box that can't reach any goal, for example in a corner
deadsquares(level::Sokoban, state::Warehouse) = state.boxes & level.dead == 0 ? 0.0 : Inf
```

### Matching Boxes and Goals

Each box needs a different goal. The heuristic is the cheapest way to match them, as if the boxes could overlap. It is optimistic, and consistent because a push changes the distances of a single box by at most 1.

It also finds more dead ends: if two boxes can only reach the same goal, there is no way to match them.

```julia
# The fewest pushes to bring each box to a different goal, if the boxes could overlap. It's Inf if
# there aren't enough goals, for example with two boxes that can only reach the same one
function matching(level::Sokoban, state::Warehouse)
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
```

The time doubles with each box. It is fine for the levels here, but with more than about 10 boxes the [Hungarian algorithm](https://en.wikipedia.org/wiki/Hungarian_algorithm) is a better choice.

### Frozen Boxes

Boxes can also block each other. For example four of them in a square can't be pushed anymore, and unless they are all on goals the level is impossible:

```julia
# If a box can never be pushed again without making the level impossible. It must be blocked in both
# axes: by a wall, by dead squares on both sides or by another box that is blocked too. The boxes
# already being checked are in `blocked` and count as walls
function isfrozen(level::Sokoban, boxes::Squares, box, blocked = zero(Squares))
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
function matchingandfrozen(level::Sokoban, state::Warehouse)
  outside = each(state.boxes & ~level.goals)
  return any(box -> isfrozen(level, state.boxes, box), outside) ? Inf :
         matching(level, state)
end
```

## Results

These are the states explored by `astar` in the three levels above, with the time on a single core:

| Heuristic                 | Level 1, 22 pushes | Level 2, 33 pushes  | Level 3, 31 pushes  |
|:------------------------- |:------------------ |:------------------- |:------------------- |
| None                      | 831,858 (4.2 s)    | not solved in 25 s  | not solved in 25 s  |
| Dead squares              | 103,884 (0.36 s)   | 1,237,500 (7.7 s)   | 3,406,566 (16 s)    |
| Matching                  | 9,753 (0.04 s)     | 13,075 (0.06 s)     | 104,183 (0.5 s)     |
| Matching and frozen boxes | 8,684 (0.04 s)     | 7,981 (0.04 s)      | 74,222 (0.4 s)      |

Only knowing which squares are dead makes the first level 8 times smaller, without any estimate of the pushes. The frozen boxes matter less here, because the matching is already close to the real cost. They help more when the boxes are in each other's way, like in the second level.

`moves` returns the steps of the player before each push, and the push in uppercase. Together they are a solution in the usual format, that most Sokoban programs can play:

```julia
using AStarSearch, AStarSearchPuzzles

level = Sokoban(AStarSearchPuzzles.SokobanPuzzle.LEVELS[1])
join(moves(level, solve(level).path))
```

### Other Algorithms

A higher [`weight`](@ref astar) usually trades the quality of the solution for time. Here it depends on the level:

| `weight` | Level 1              | Level 2              | Level 3               |
|:-------- |:-------------------- |:-------------------- |:--------------------- |
| 1        | 22 pushes, 8,684     | 33 pushes, 7,981     | 31 pushes, 74,222     |
| 2        | 24 pushes, 810       | 37 pushes, 9,890     | 37 pushes, 389,436    |
| 5        | 28 pushes, 335       | 37 pushes, 21,625    | 39 pushes, 550,310    |

In the third level a weight of 2 explores 5 times more states, and the solution is worse. We took 31 of those states at random, and the level was already impossible in all of them, without the heuristic seeing it. A likely reason is that the search hurries to put the boxes on the nearest goals, where they close the way to the others. Then it has to try everything that is left before it goes back.

  - [`anytime_astar`](@ref) starts from a high weight, so it has the same problem: 5 s instead of 0.4 s in the third level
  - [`idastar`](@ref) uses very little memory and is 5 to 6 times slower
  - [`bidirectional_astar`](@ref) can't be used, because there isn't a single goal state

## References

  - Junghanns, A. and Schaeffer, J. (2001). [Sokoban: Enhancing general single-agent search methods using domain knowledge](https://doi.org/10.1016/S0004-3702%2801%2900109-6). Artificial Intelligence 129(1-2), 219-251
  - Culberson, J. (1997). [Sokoban is PSPACE-complete](https://era.library.ualberta.ca/items/f551dfd8-c8e6-4e78-883d-3afbee5bce83). Technical Report TR97-02, University of Alberta

Junghanns and Schaeffer use the matching and the dead squares with IDA\*, and add many other techniques, such as tables of small groups of boxes and walls that make a level impossible. Even so, with a limit of 20 million states they solve 57 of the 90 classic levels: the ones here are random rooms, with fewer boxes. Culberson proves that deciding if a level can be solved is PSPACE-complete.
