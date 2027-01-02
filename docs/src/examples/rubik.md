# Rubik's Cube Example

The [Rubik's Cube](https://en.wikipedia.org/wiki/Rubik%27s_Cube) has about 4.3·10¹⁹ positions. Turning a face by 90 degrees in either direction, or by 180, counts as one turn, so there are 18 of them from every position. [Every cube can be solved in at most 20 turns](https://www.cube20.org), and the goal of this example is to find the fewest.

![The solution of an unfolded cube that needs 8 turns](./rubik.gif)

!!! tip "Speed"
    `astar` expands about 170,000 cubes per second: it solves one that needs 12 turns after 234,887 of them, in 1.4 s. `parallel_idastar` visits about 2 million cubes per second with 4 threads. See [Speed](../speed.md) for the computer and the other puzzles.

This puzzle is in the [puzzles package](../puzzles.md), as `RubiksCube`. The complete code can be found in [`rubik.jl`](https://github.com/PaoloSarti/AStarSearch.jl/blob/main/lib/AStarSearchPuzzles/src/rubik.jl).

## State Representation

It is enough to know where one sticker of each piece is, because it also tells where the others are. There are 24 places for the stickers of the 8 corners, and 24 for the ones of the 12 edges, so each piece takes 5 bits: the state is made of two `UInt64`, one for the corners and one for the edges.

Instead of writing by hand where each piece goes, the turns are computed once by rotating the stickers in space, and saved in a table with the new place of each sticker after each of the 18 turns. Then turning a face is only a read from the table for each piece.

## Pattern Databases

As in the [24 puzzle](24puzzle.md), a [`PatternDatabase`](@ref) has the exact number of turns needed by some of the pieces, ignoring the others. Here a turn moves 8 pieces, that can be in different groups, so the costs can't be added and the heuristic is the highest one. There is a database for the corners and two for the edges, that are split in two groups.

This is the heuristic that Korf used to solve random cubes for the first time (see the [References](../references.md#Pattern-databases)). With all the corners and two groups of 6 edges the tables have the same averages as in his paper: 8.764 turns for the corners and 7.668 for the edges.

### Any Goal

The turns that go from a cube to another one don't depend on the colors: after renaming the pieces, the second cube becomes the solved one. So the same tables work for any goal, and [`bidirectional_astar`](@ref) can use them for both of its searches.

## Solving the Cube

```julia
using AStarSearch, AStarSearchPuzzles

puzzle = RubiksCube("L2 U L F' L2 U B' F D' B F' U'")
result = solve(puzzle)
join(moves(puzzle, result.path), " ") # "U B' F D B F' U' L2 F L' U' L2"
```

The cube is displayed unfolded, with the upper face at the top and the front one below it:

```
julia> RubiksCube("R")
RubiksCube:
      U U F
      U U F
      U U F
L L L F F D R R R U B B
L L L F F D R R R U B B
L L L F F D R R R U B B
      D D B
      D D B
      D D B
```

The first time `solve` makes the databases, with 5 corners and two groups of 5 edges, then all the cubes use the same ones. Larger databases solve harder cubes:

```julia
using AStarSearchPuzzles.RubikPuzzle: CubeHeuristic

heuristic = CubeHeuristic(7, 6)
solve(RubiksCube(14); heuristic)
```

Two sizes of the databases, on the same scrambled cubes. The times to make them are with 2 threads:

| Pieces in the databases                | Memory | Time to make them |
|:-------------------------------------- |:------ |:----------------- |
| 5 corners and two groups of 5 edges    | 8 MB   | 4 s               |
| All the corners, two groups of 6 edges | 173 MB | 105 s             |

| Turns of the scramble | Best solution | `astar`, small databases | `bidirectional_astar`, small | `astar`, large | `bidirectional_astar`, large |
|:--------------------- |:------------- |:------------------------ |:---------------------------- |:-------------- |:---------------------------- |
| 12                    | 12            | 2.0 s                    | 1.5 s                        | 0.02 s         | 0.05 s                       |
| 13                    | 13            | more than 12 s           | more than 12 s               | 0.6 s          | 0.8 s                        |
| 14                    | 12            | 3.9 s                    | 2.0 s                        | 0.06 s         | 0.2 s                        |
| 14                    | 13            | more than 12 s           | more than 12 s               | 0.3 s          | 0.6 s                        |
| 16                    | 13            | more than 12 s           | more than 12 s               | 1.6 s          | 1.9 s                        |

Most cubes need 17 or 18 turns, and they are too hard for this example: in Korf's paper the ones with 18 needed from 260 billion to a thousand billion cubes to be explored.
