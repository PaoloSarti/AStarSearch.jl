# AStarSearchPuzzles.jl

Puzzles ready to be solved with the search functions of [AStarSearch.jl](https://github.com/PaoloSarti/AStarSearch.jl): mazes, the 15 and the 24 puzzle, the Rubik's Cube, the torus puzzle, pancake sorting, the Tower of Hanoi with four pegs, Sokoban, sequence alignment, a rover between rocks, the lowest point of an unknown function and planning.

```julia
using AStarSearch, AStarSearchPuzzles

puzzle = Hanoi(8)
result = solve(puzzle)                # with `astar`
solve(puzzle, idastar; timeout = 10)  # with another algorithm
moves(puzzle, result.path)
showstate(puzzle, result.path[2])     # display a state
```

See the [documentation](https://paolosarti.github.io/AStarSearch.jl/dev/puzzles/), that also explains how to add your own puzzle.
