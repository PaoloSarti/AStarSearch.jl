# Speed

How fast a search is depends on two numbers:

  - **How many states it expands** to find the path. It depends on the algorithm and on the heuristic, not on the computer: `astar` always expands the same ones for the same problem
  - **How many states it expands in a second**. It depends on the computer, and on how much work each state needs

These are both of them for the [puzzles of the examples](puzzles.md):

![States expanded in a second in each puzzle, by astar and by parallel_idastar with 4 threads](assets/speed.png)

With `astar`, on a single core:

| Puzzle                                      | Problem                         | States expanded |   Time | States per second |
|:------------------------------------------- |:------------------------------- | ---------------:| ------:| -----------------:|
| [Maze](examples/maze.md)                    | 1000x1000                       |       1,001,828 | 0.36 s |       2.8 million |
| [Knight](examples/knight.md)                | To (1000, 650), no heuristic    |       4,226,296 |  2.6 s |       1.6 million |
| [15 puzzle](examples/15puzzle.md)           | 56 moves                        |       1,163,700 | 0.81 s |       1.4 million |
| [Tower of Hanoi](examples/hanoi.md)         | 12 discs, 81 moves              |       3,442,729 |  3.3 s |       1.0 million |
| [24 puzzle](examples/24puzzle.md)           | 52 moves                        |          38,883 | 0.07 s |           590,000 |
| [Pancakes](examples/pancake.md)             | 12 pancakes, least effort       |       1,024,064 |  2.6 s |           390,000 |
| [Rover](examples/smoothing.md)              | A point every 2 cm              |         233,760 | 0.72 s |           320,000 |
| [Torus puzzle](examples/torus.md)           | Shuffled with 100 moves         |          58,556 | 0.23 s |           260,000 |
| [Rubik's Cube](examples/rubik.md)           | 12 turns                        |         234,887 |  1.4 s |           170,000 |
| [Sokoban](examples/sokoban.md)              | Level 3, 31 pushes              |          74,222 | 0.57 s |           130,000 |
| [Parking](examples/parking.md)              | Street, bins of 12.5 cm         |          67,033 | 0.63 s |           110,000 |
| [Sequence alignment](examples/alignment.md) | 8 proteins, gap penalty 5       |          31,693 | 0.97 s |            33,000 |
| [Planning](examples/planning.md)            | Logistics, 3 cities, 6 packages |           2,651 | 0.98 s |             2,700 |

With the other algorithms, in states per second on the same problems. The parallel ones use 4 threads:

| Puzzle             |   `idastar` | `parallel_astar` | `parallel_idastar` |
|:------------------ | -----------:| ----------------:| ------------------:|
| Maze               | 1.4 million |      1.2 million |        2.0 million |
| Knight             | 1.9 million |      3.0 million |        7.0 million |
| 15 puzzle          | 5.8 million |      3.4 million |         18 million |
| Tower of Hanoi     | 2.5 million |      2.8 million |        8.1 million |
| 24 puzzle          |     800,000 |      2.3 million |        3.0 million |
| Pancakes           | 2.5 million |      1.3 million |        8.6 million |
| Rover              |     310,000 |          410,000 |            830,000 |
| Torus puzzle       |     370,000 |          870,000 |        2.2 million |
| Rubik's Cube       |     500,000 |          580,000 |        2.0 million |
| Sokoban            |      78,000 |          240,000 |            200,000 |
| Parking            |     110,000 |          380,000 |            300,000 |
| Sequence alignment |      76,000 |          130,000 |            190,000 |
| Planning           |       1,200 |            8,800 |              4,000 |

Measured with Julia 1.13 on a virtual machine with 4 cores of a 2.3 GHz Intel Xeon, and the parking on a similar one at 2.1 GHz. Read them as orders of magnitude: they change with the computer, with the problem and between runs. The tables of the heuristics are made before the search, and their time is not included, like the one of the compilation. The knight has no heuristic here because with the one of its example `astar` only expands 550 states, in less than a millisecond.

## How to Read the Numbers

More states in a second don't always mean a shorter search:

  - **The work for each state** is different. Expanding a state means generating all its neighbours and estimating the cost of each one: a place in the maze has at most 4 of them, a cube has 18 and a cell of the alignment up to 255. In the planning example nearly all the time is spent in the heuristic, that also makes the states to expand very few
  - **A stronger heuristic** is often slower, but it can avoid most of the states. In the measurements of the [Sokoban page](examples/sokoban.md), `astar` solves the third level in 16 s, after 3,406,566 states, when it only knows the dead squares, and in 0.4 s, after 74,222 states, with the best heuristic, even if it expands fewer of them in a second
  - **`idastar` and `parallel_idastar`** don't store the states, so they are often the fastest ones to expand them, but they count the same state each time that they visit it again. In the 15 puzzle of the table `idastar` expands 5 times the states of `astar`, and takes slightly longer. For the knight, the maze, Hanoi, the rover, the parking, the alignment and the planning problem neither of them ended in 5 seconds, that is when they were stopped
  - **The parallel searches** don't expand exactly the same states each time, and can expand more or less of them than `astar`

See [Choosing an Algorithm](algorithms.md) for which one fits a problem, and the [Comparison with Node and Python](comparison.md) for how the same searches do in other languages.

## How to Measure It

The result of each search has the number of expanded states, in `closedsetsize`:

```julia
using AStarSearch, AStarSearchPuzzles

puzzle = Puzzle15([6 12 5 9; 1 0 15 10; 3 4 8 14; 11 13 7 2])
solve(puzzle) # the first time Julia might have to compile something
time = @elapsed result = solve(puzzle)
result.closedsetsize        # 1163700
result.closedsetsize / time # the states expanded in a second
```

To make the whole table on your computer, from a clone of the repository:

```
julia --project=examples -e 'using Pkg; Pkg.instantiate()'
julia --project=examples --threads=4 benchmark/speed.jl
```
