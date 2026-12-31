# AStarSearchPuzzles.jl

Puzzles ready to be solved with the search functions of [AStarSearch.jl](https://github.com/PaoloSarti/AStarSearch.jl): the Tower of Hanoi with four pegs, the 15 puzzle and Sokoban.

```julia
using AStarSearch, AStarSearchPuzzles

puzzle = Hanoi(8)
result = solve(puzzle)                # with `astar`
solve(puzzle, idastar; timeout = 10)  # with another algorithm
moves(puzzle, result.path)
```

See the [documentation](https://paolosarti.github.io/AStarSearch.jl/dev/puzzles/), that also explains how to add your own puzzle.
