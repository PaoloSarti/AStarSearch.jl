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

Where the player is exactly doesn't matter, only which squares can be reached without pushing. All the positions that can reach each other are the same state, that keeps only the first one.

## Moves

Each move is a push, so all of them cost 1, no matter how many steps the player needs to get there. To find them, first look where the player can go, then try to push each box in the four directions.

The goal is a condition on the boxes, the `isgoal` of the search, because the player can end anywhere.

## Heuristic

### Dead Squares

From some squares a box can't reach any goal, even if it is alone: the corners, but also all the squares along a wall without goals. To find them, start from each goal and pull a box in all the possible ways. This also gives the number of pushes from each square to each goal.

The heuristic returns `Inf` for the states that can't reach the goal, and A\* [ignores them](@ref "Dead Ends").

### Matching Boxes and Goals

Each box needs a different goal. The heuristic is the cheapest way to match them, as if the boxes could overlap. It is optimistic, and consistent because a push changes the distances of a single box by at most 1.

It also finds more dead ends: if two boxes can only reach the same goal, there is no way to match them.

The time doubles with each box. It is fine for the levels here, but with more than about 10 boxes the [Hungarian algorithm](https://en.wikipedia.org/wiki/Hungarian_algorithm) is a better choice.

### Frozen Boxes

Boxes can also block each other. For example four of them in a square can't be pushed anymore, and unless they are all on goals the level is impossible. A box is frozen if it is blocked in both directions, horizontal and vertical: by a wall, by dead squares on both sides or by another box that is frozen too. The heuristic is `Inf` if a box out of the goals is frozen.

## Solving a Level

The three levels above are in `LEVELS`, and `Sokoban` also accepts any other level as text:

```julia
using AStarSearch, AStarSearchPuzzles

level = Sokoban(AStarSearchPuzzles.SokobanPuzzle.LEVELS[1])
result = solve(level)
join(moves(level, result.path))
```

`moves` returns the steps of the player before each push, and the push in uppercase. Together they are a solution in the usual format, that most Sokoban programs can play.

## Results

The default heuristic is the matching with the frozen boxes. The simpler ones are in the package too:

```julia
using AStarSearchPuzzles.SokobanPuzzle: deadsquares, matching

solve(level; heuristic = matching(level))
solve(level; heuristic = deadsquares(level))
```

These are the states explored by `astar` in the three levels above, with the time on a single core:

| Heuristic                 | Level 1, 22 pushes | Level 2, 33 pushes  | Level 3, 31 pushes  |
|:------------------------- |:------------------ |:------------------- |:------------------- |
| None                      | 831,858 (4.2 s)    | not solved in 25 s  | not solved in 25 s  |
| Dead squares              | 103,884 (0.36 s)   | 1,237,500 (7.7 s)   | 3,406,566 (16 s)    |
| Matching                  | 9,753 (0.04 s)     | 13,075 (0.06 s)     | 104,183 (0.5 s)     |
| Matching and frozen boxes | 8,684 (0.04 s)     | 7,981 (0.04 s)      | 74,222 (0.4 s)      |

Only knowing which squares are dead makes the first level 8 times smaller, without any estimate of the pushes. The frozen boxes matter less here, because the matching is already close to the real cost. They help more when the boxes are in each other's way, like in the second level.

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
