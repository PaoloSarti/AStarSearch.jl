# Maze Pathfinding Example

This example shows how to use AStarSearch.jl to solve a simple maze pathfinding problem. This puzzle is in the [puzzles package](../puzzles.md), as `Maze`. The complete code can be found in [`maze.jl`](https://github.com/PaoloSarti/AStarSearch.jl/blob/main/lib/AStarSearchPuzzles/src/maze.jl).

!!! tip "Speed"
    `astar` expands about 2.8 million places per second: in a maze of 1000x1000 cells it finds the path after 1,001,828 of them, in 0.36 s. See [Speed](../speed.md) for the computer and the other puzzles.

## State and Heuristic

The maze is a matrix where `true` is a wall and `false` an open path. The state is a position in the matrix, a `CartesianIndex`, and from each one it is possible to go up, down, left and right, if there isn't a wall.

The heuristic is the Manhattan distance: the rows plus the columns between the position and the goal.

## Solving the Maze

```julia
using AStarSearch, AStarSearchPuzzles

# Create a maze (true = wall, false = path)
walls = [
  0 0 1 0 0
  0 1 0 0 0
  0 1 0 0 1
  0 0 0 1 1
  1 0 1 0 0
] .== 1

puzzle = Maze(walls, CartesianIndex(1, 1), CartesianIndex(1, 5)) # start and goal
result = solve(puzzle)
result.status # :success, or :nopath if the goal can't be reached
result.cost # 10
moves(puzzle, result.path) # ["down", "down", "down", "right", ...]
```

It can also make random mazes and print the solution:

```julia
puzzle = Maze(4, 9)
AStarSearchPuzzles.MazePuzzle.showpath(puzzle, solve(puzzle).path)
```

```
###################
#*  #       #   # #
#*# ####### # ### #
#*#     #   # #   #
#*##### # ### # ###
#***#     #   #   #
# #*####### ##### #
# #***************#
###################
```

## Visual Example

[`examples/maze.jl`](https://github.com/PaoloSarti/AStarSearch.jl/blob/main/examples/maze.jl) draws the solution of a random maze with Makie:

![Solved Maze](./solved_maze.png)

This image shows a 100×100 maze with the solution path highlighted. The darker lines are the passages and the lighter ones the walls, while the green line shows the shortest path found by the A* algorithm.

This example demonstrates how AStarSearch.jl can be used for grid-based pathfinding problems. The same approach can be extended to more complex grids, different movement patterns, or custom cost functions.
