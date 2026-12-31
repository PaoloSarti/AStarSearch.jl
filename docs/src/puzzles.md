# Puzzles Package

Some of the examples are also in a package of their own, `AStarSearchPuzzles`, so you can try them without copying the code. It is in the same repository, in [`lib/AStarSearchPuzzles`](https://github.com/PaoloSarti/AStarSearch.jl/tree/main/lib/AStarSearchPuzzles). It isn't registered yet, but it can be installed from there:

```julia
using Pkg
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

The searches with `astar` are already compiled when the package is installed, so also the first one is fast.

## Puzzles

```@docs
Hanoi
Puzzle15
Sokoban
```

The [Tower of Hanoi](examples/hanoi.md), [15 puzzle](examples/15puzzle.md) and [Sokoban](examples/sokoban.md) pages explain how they work.

## Interface

```@docs
AStarSearchPuzzles
AStarSearchPuzzles.Puzzle
AStarSearchPuzzles.solve(::Puzzle)
moves
```
