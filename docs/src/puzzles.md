# Puzzles Package

The examples of these pages are in a package of their own, `AStarSearchPuzzles`, so you can try them without copying the code. It is in the same repository, in [`lib/AStarSearchPuzzles`](https://github.com/PaoloSarti/AStarSearch.jl/tree/main/lib/AStarSearchPuzzles). To install it:

```julia
using Pkg
Pkg.add(["AStarSearch", "AStarSearchPuzzles"])
```

If Julia doesn't find it, because it isn't in the registry yet, install it from the repository. Do the same for `Knight`, `Parking` and the finer paths of `Rover`, that aren't in version 0.1.0:

```julia
Pkg.add("AStarSearch")
Pkg.add(url = "https://github.com/PaoloSarti/AStarSearch.jl", subdir = "lib/AStarSearchPuzzles")
```

Each puzzle has a type, and `solve` finds its solution:

```julia
using AStarSearch, AStarSearchPuzzles

puzzle = Hanoi(8)
result = solve(puzzle)
result.cost # 33
moves(puzzle, result.path) # the disc that is moved each time, and its new peg
```

The second argument is the algorithm, `astar` if there isn't one. All the others are passed to it, and they replace the ones of the puzzle:

```julia
solve(puzzle, idastar; timeout = 10)
solve(puzzle, bidirectional_astar; heuristic = defaultheuristic)
```

The searches with `astar` are already compiled when the package is installed, so also the first one is fast. The exceptions are the 24 puzzle and the Rubik's Cube, whose pattern databases are made at the first search and take some seconds.

## Displaying the States

Many states are packed in a number, that isn't readable. `showstate` prints them in the same way as the puzzle:

```julia
puzzle = Puzzle15([1 2 3 4; 5 7 11 8; 9 6 0 12; 13 10 14 15])
result = solve(puzzle)
result.path[2] # 0xfeadcb6980754321
showstate(puzzle, result.path[2])
#  1  2  3  4
#  5  7     8
#  9  6 11 12
# 13 10 14 15
```

To print the whole solution:

```julia
for state in result.path
  showstate(puzzle, state)
  println()
end
```

## Puzzles

```@docs
Knight
Maze
Puzzle15
Puzzle24
RubiksCube
Torus
Pancakes
Hanoi
Sokoban
Alignment
Rover
Parking
Planning
```

Each one has a page that explains how it works: [knight moves](examples/knight.md), [maze](examples/maze.md), [15 puzzle](examples/15puzzle.md), [24 puzzle](examples/24puzzle.md), [Rubik's Cube](examples/rubik.md), [torus puzzle](examples/torus.md), [pancake sorting](examples/pancake.md), [Tower of Hanoi](examples/hanoi.md), [Sokoban](examples/sokoban.md), [sequence alignment](examples/alignment.md), [rover](examples/smoothing.md), [parking](examples/parking.md) and [planning](examples/planning.md).

## Interface

```@docs
AStarSearchPuzzles
AStarSearchPuzzles.Puzzle
AStarSearchPuzzles.solve(::Puzzle)
moves
showstate
```
