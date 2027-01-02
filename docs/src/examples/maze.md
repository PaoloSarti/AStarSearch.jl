# Maze Pathfinding Example

This example shows how to use AStarSearch.jl to solve a simple maze pathfinding problem. This puzzle is in the [puzzles package](../puzzles.md), as `Maze`. The complete code can be found in [`maze.jl`](https://github.com/PaoloSarti/AStarSearch.jl/blob/main/lib/AStarSearchPuzzles/src/maze.jl).

!!! tip "Speed"
    `astar` expands about 2.8 million places per second: in a maze of 1000x1000 cells it finds the path after 1,001,828 of them, in 0.36 s. See [Speed](../speed.md) for the computer and the other puzzles.

We'll represent the maze as a 2D grid where `true` represents walls and `false` represents open paths.

## Problem Setup

We'll use `CartesianIndex` to represent positions in the maze:

```julia
const UP = CartesianIndex(-1, 0)
const DOWN = CartesianIndex(1, 0)
const LEFT = CartesianIndex(0, -1)
const RIGHT = CartesianIndex(0, 1)
const DIRECTIONS = [UP, DOWN, LEFT, RIGHT]
```

## Neighbor Generation

For each position in the maze, we need to generate valid neighboring positions:

```julia
function mazeneighbours(walls, place)
  res = CartesianIndex{2}[]
  for direction in DIRECTIONS
    next = place + direction
    # Check if neighbor is within bounds and not a wall
    if checkbounds(Bool, walls, next) && !walls[next]
      push!(res, next)
    end
  end
  return res
end
```

## Heuristic Function

We'll use Manhattan distance as our heuristic:

```julia
manhattan(a, b) = abs(a[1] - b[1]) + abs(a[2] - b[2])
```

## Solving the Maze

Putting it all together:

```julia
using AStarSearch

# Create a maze (true = wall, false = path)
maze = [
  0 0 1 0 0
  0 1 0 0 0
  0 1 0 0 1
  0 0 0 1 1
  1 0 1 0 0
] .== 1

# Define start and goal positions
start = CartesianIndex(1, 1)
goal = CartesianIndex(1, 5)

# Find the path
result = astar(place -> mazeneighbours(maze, place), start, goal; heuristic = manhattan)

if result.status == :success
  println("Path found with length $(result.cost)!")
  # Print the path
  for position in result.path
    println(position)
  end
else
  println("No path found to goal!")
end
```

## With the Puzzles Package

The [puzzles package](../puzzles.md) already has all of this:

```julia
using AStarSearch, AStarSearchPuzzles

puzzle = Maze(maze, start, goal)
result = solve(puzzle)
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
