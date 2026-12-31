"""
    Puzzle

The supertype of all the puzzles. A puzzle is an object with its parameters, such as the number of
discs of [`Hanoi`](@ref), and these functions tell how to search its solution:

  - `AStarSearchPuzzles.start(puzzle)`: the initial state
  - `AStarSearchPuzzles.goal(puzzle)`: the final state
  - `AStarSearchPuzzles.neighbours(puzzle, state)`: the states that can be reached with a move
  - `AStarSearchPuzzles.heuristic(puzzle)`: a function of a state and the goal that estimates the
    cost between them. It is called once for each search, so it can prepare some tables
  - `AStarSearchPuzzles.options(puzzle)`: other arguments of the search, such as `cost` or `isgoal`,
    in a named tuple. It is empty by default
  - `moves(puzzle, path)`: the moves between the states of a path, see [`moves`](@ref)

To add your own puzzle, make a type for it and define a method of these functions. Don't define
`solve` or any other function of a package directly for the states: they are often plain numbers, or
other types that belong to somebody else.
"""
abstract type Puzzle end

function start end
function goal end
function neighbours end
function heuristic end
options(::Puzzle) = (;)

"""
    moves(puzzle::Puzzle, path)

The moves between the states of a path, such as the one in the result of [`solve`](@ref), in a
vector with an element for each of them. Each puzzle has its own way to describe a move.
"""
function moves end

"""
    solve(puzzle::Puzzle, algorithm = astar; kwargs...)

Solve a puzzle with one of the search functions of AStarSearch.jl, and return its result.

All the other arguments are passed to the algorithm, for example `timeout`. They replace the ones of
the puzzle, so it is also possible to try another `heuristic`, a function of a state and the goal.

This is a method of `CommonSolve.solve`, the same function that the packages of SciML use, so they
can be loaded together without conflicts.

```julia
result = solve(Hanoi(8), idastar; timeout = 10)
result.cost # 33
```
"""
function CommonSolve.solve(
  puzzle::Puzzle,
  algorithm = astar;
  heuristic = AStarSearchPuzzles.heuristic(puzzle),
  kwargs...,
)
  return algorithm(
    state -> neighbours(puzzle, state),
    start(puzzle),
    goal(puzzle);
    heuristic,
    options(puzzle)...,
    kwargs...,
  )
end
