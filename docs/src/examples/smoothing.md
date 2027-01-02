# Path Smoothing Example

A\* needs separate states, but many problems have continuous positions: a robot can go anywhere, not only through the points of a grid. This example combines two tools that are good at different things:

 1. `astar` finds the best path on a grid. It chooses which way to go around the obstacles, but the path has corners, and only 8 directions
 2. An optimizer moves the points of that path freely, to make it smooth and faster. Alone it would hardly find a good way between the obstacles

![A* explores the grid and finds a path, then the optimizer makes it smooth](./smoothing.gif)

!!! tip "Speed"
    `astar` expands about 320,000 points per second: with a point every 2 cm it finds the path after 233,760 of them, in 0.7 s. See [Speed](../speed.md) for the computer and the other puzzles.

A rover has to cross a field in the shortest time. It can't touch the rocks, in gray, and it is slower on the sand, that is darker where it is softer.

The optimizer comes from [Metaheuristics.jl](https://github.com/jmejia8/Metaheuristics.jl). AStarSearch.jl doesn't depend on it, only the example does. The complete code is in two files: [`rover.jl`](https://github.com/PaoloSarti/AStarSearch.jl/blob/main/lib/AStarSearchPuzzles/src/rover.jl), in the [puzzles package](../puzzles.md), has the field and the search on the grid, as the puzzle `Rover`, and [`examples/smoothing.jl`](https://github.com/PaoloSarti/AStarSearch.jl/blob/main/examples/smoothing.jl) the optimization and the images.

There is also a way that only needs `astar`: [more launches](#More-Launches) on finer and finer grids, each one around the path of the previous one.

## Travel Time

The field has a list of rocks and one of soft areas, both with a center and a radius. Without sand a meter takes a second, and up to 4 in the center of a soft area. Both the search and the optimizer minimize the same travel time.

A move is only valid if its distance from the center of each rock is at least the radius. How far it goes inside the rock tells the optimizer how to fix a path that isn't valid.

## Path on the Grid

The states are the cells of the grid, as integers. Positions in meters would be a bad choice: after a few sums of decimal numbers, the same place could have slightly different coordinates, and count as two states.

A move goes at most `reach` cells away on each axis. With a `reach` of 1, the default, there are 8 directions. The heuristic is the time in a straight line without sand, that is never more than the real one.

```julia
using AStarSearch, AStarSearchPuzzles

puzzle = Rover(; step = 0.25) # on the field of the images
result = solve(puzzle)
AStarSearchPuzzles.RoverPuzzle.positions(puzzle, result.path) # in meters
```

To draw the animation, the complete code also saves the cells in the order in which `astar` calls `neighbours`: it calls it once for each state that it explores. The second argument of `solve` can be any function with the same arguments as `astar`, so it is a small one that saves the cell and then calls `astar`.

## More Launches

The path on the grid is blocky for two reasons. The points are far from each other, and there are only 8 directions: this one doesn't change with a finer grid. So each launch of `astar` halves the distance between the points, and also allows longer moves, in more directions. To keep it fast, it only uses the points near the path of the previous launch, in a corridor.

`Rover(puzzle, path; reach)` makes the puzzle for the next launch. By default the corridor is 4 points wide on each side:

```julia
function launches(puzzle = Rover(); reaches = (3, 4, 5, 5))
  result = solve(puzzle)
  for reach in reaches
    puzzle = Rover(puzzle, result.path; reach)
    result = solve(puzzle)
  end
  return puzzle, result
end

puzzle, result = launches()
result.cost # 35.02
```

![The first, the second and the fifth launch, with the corridor where each one searches](./launches.png)

| Launch | Distance between the points | Directions | Travel time | Cells explored |
|:------ |:--------------------------- |:---------- |:----------- |:-------------- |
| 1      | 50 cm                       | 8          | 39.20 s     | 441            |
| 2      | 25 cm                       | 32         | 36.09 s     | 543            |
| 3      | 12.5 cm                     | 48         | 35.53 s     | 1,198          |
| 4      | 6.25 cm                     | 80         | 35.18 s     | 2,621          |
| 5      | 3.1 cm                      | 80         | 35.02 s     | 5,751          |

The result is the best path near the previous one, not always the best of the whole fine grid. The first launch chooses the way around the obstacles: if its grid is too coarse to see a narrow gap, the other ones won't use it.

## Smooth Path

The path is reduced to 12 points at the same distance from each other. The rover follows a curve that goes through all of them, a [Catmull-Rom spline](https://en.wikipedia.org/wiki/Centripetal_Catmull%E2%80%93Rom_spline).

The optimizer works on the 24 coordinates of these points. For each attempt it needs the travel time, and how much the curve goes inside the rocks, that has to be 0. Its first attempts are the path of `astar` and some random variations of it, given with `set_user_solutions!`. The function `smooth` of [`examples/smoothing.jl`](https://github.com/PaoloSarti/AStarSearch.jl/blob/main/examples/smoothing.jl) does it.

## Results

![The path on the grid, the one that starts from it and the one that starts from random points](./smoothing.png)

These are the results with 5 different random seeds. The run time is with a single thread, without the time that Julia needs to compile the code:

| Method                                   | Travel time    | Valid paths | Run time |
|:---------------------------------------- |:-------------- |:----------- |:-------- |
| `astar`, a point every 50 cm             | 39.2 s         | always      | 1.8 ms   |
| `astar`, 5 launches                      | 35.0 s         | always      | 0.22 s   |
| Optimizer that starts from `astar`       | 35.1 to 35.6 s | 5 of 5      | 2.8 s    |
| Optimizer that starts from random points | 38.5 to 40.9 s | 3 of 5      | 4.3 s    |

The optimizer needs 0.1 to 0.3 seconds to do better than the path on the grid, and about 1 second to get within 1% of its final result.

The random start only finds longer ways around, or paths that go through the rocks. A different optimizer, or more time, could do better, but the path of `astar` is almost free.

On this field the launches are as good as the optimizer, and much faster. The optimizer only moves 12 points, with more of them it could find a slightly better path in more time.

## When to Use It

First try a finer grid, that is simpler and keeps the guarantee of the best path on that grid, then more launches. With a single launch and 8 directions `astar` is fast, but it isn't enough:

| Distance between the points | Travel time | Cells explored | Run time |
|:--------------------------- |:----------- |:-------------- |:-------- |
| 50 cm                       | 39.2 s      | 441            | 1.5 ms   |
| 25 cm                       | 37.8 s      | 1,579          | 4.7 ms   |
| 12.5 cm                     | 37.3 s      | 6,175          | 17 ms    |
| 6.25 cm                     | 36.8 s      | 24,193         | 66 ms    |
| 3.1 cm                      | 36.5 s      | 96,168         | 280 ms   |

It gets closer, but slowly: the moves only have 8 directions, so a line at any other angle is always longer. The launches solve this problem, so the optimizer is worth it when:

  - The path has to be really smooth: the one of the launches is still made of short straight moves
  - The cost depends on the shape of the whole path, like a limit on how tight the turns are. In `astar` it would have to be a part of the state
  - There are more dimensions, where a fine grid has too many points

The result isn't guaranteed to be the best one. The optimizer mostly keeps the way around the obstacles chosen on the grid, so if the grid is too coarse to see a narrow gap, the smooth path won't use it either.
