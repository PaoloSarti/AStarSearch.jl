"""
    Puzzle

The supertype of all the puzzles. A puzzle is an object with its parameters, such as the number of
discs of [`Hanoi`](@ref), and these functions tell how to search its solution:

  - `AStarSearchPuzzles.start(puzzle)`: the initial state
  - `AStarSearchPuzzles.goal(puzzle)`: the final state
  - `AStarSearchPuzzles.neighbours(puzzle, state)`: the states that can be reached with a move
  - `AStarSearchPuzzles.heuristic(puzzle)`: a function of a state and the goal that estimates the
    cost between them. It is called once for each search, so it can prepare some tables
  - `AStarSearchPuzzles.predecessors(puzzle, state)`: the states that can reach this one with a move,
    for `bidirectional_astar`. By default they are the neighbours, that is wrong if some moves can't
    be undone
  - `AStarSearchPuzzles.options(puzzle)`: other arguments of the search, such as `cost` or `isgoal`,
    in a named tuple. It is empty by default
  - `moves(puzzle, path)`: the moves between the states of a path, see [`moves`](@ref)
  - `showstate(io, puzzle, state)`: writes a state in a readable way, see [`showstate`](@ref). By
    default it is displayed as any other value

To add your own puzzle, make a type for it and define a method of these functions. Don't define
`solve` or any other function of a package directly for the states: they are often plain numbers, or
other types that belong to somebody else.
"""
abstract type Puzzle end

function start end
function goal end
function neighbours end
function heuristic end
predecessors(puzzle::Puzzle, state) = neighbours(puzzle, state)
options(::Puzzle) = (;)

# The arguments that only some of the algorithms know
algorithmoptions(::Puzzle, algorithm) = (;)
algorithmoptions(puzzle::Puzzle, ::typeof(bidirectional_astar)) =
  (; predecessors = state -> predecessors(puzzle, state))

"""
    moves(puzzle::Puzzle, path)

The moves between the states of a path, such as the one in the result of [`solve`](@ref), in a
vector with an element for each of them. Each puzzle has its own way to describe a move.
"""
function moves end

"""
    showstate([io = stdout], puzzle::Puzzle, state)

Print a state, such as the ones of the path in the result of [`solve`](@ref), in the same way as the
puzzle itself. Many states are a single number, that isn't readable without the puzzle.

```julia
puzzle = Puzzle15(20)
result = solve(puzzle)
showstate(puzzle, result.path[2]) # after the first move
```
"""
showstate(io::IO, ::Puzzle, state) = show(io, MIME("text/plain"), state)

function showstate(puzzle::Puzzle, state)
  showstate(stdout, puzzle, state)
  return println()
end

# A puzzle is displayed as its initial state
function Base.show(io::IO, ::MIME"text/plain", puzzle::Puzzle)
  println(io, nameof(typeof(puzzle)), ":")
  return showstate(io, puzzle, start(puzzle))
end

# The rows of a table of numbers, where 0 is the empty cell
function printtable(io::IO, table)
  lines = [join(lpad(n == 0 ? "" : n, 3) for n in row) for row in eachrow(table)]
  return print(io, join(lines, "\n"))
end

# A value that takes long to compute: it is made the first time that it is needed, then it is kept
struct Once{F}
  make::F
  lock::ReentrantLock
  value::Ref{Any}
end

Once(make) = Once(make, ReentrantLock(), Ref{Any}(nothing))

function (once::Once)()
  return lock(once.lock) do
    if isnothing(once.value[])
      @info "Making the pattern databases. It is only needed once in each Julia session"
      once.value[] = once.make()
    end
    return once.value[]
  end
end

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
    algorithmoptions(puzzle, algorithm)...,
    kwargs...,
  )
end
