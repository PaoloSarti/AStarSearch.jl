# Defining a Problem

A problem is made of a start, a goal and a few functions. Only the first three arguments are mandatory, and all the search functions accept the ones of this page:

```julia
result = astar(
  neighbours,                # the states that can be reached from a state
  start,
  goal;
  heuristic = h,             # estimate of the cost to reach the goal (default: 0)
  cost = c,                  # cost of a move (default: 1)
  isgoal = (==),             # how to know if a state is the goal
  key = identity,            # what identifies a state
  timeout = Inf,             # limit on the time, in seconds
  maxcost = Inf,             # limit on the cost of the path
  upperbound = Inf,          # cost of a path that is already known
  enable_closedset = true,   # avoid visiting states again
  reopen_closedset = false,  # needed with inconsistent heuristics
  weight = 1,                # more than 1 is faster, but less precise
)
```

The [API Reference](api.md) has the complete description of each one, and [Choosing an Algorithm](algorithms.md) the differences between the search functions.

## How A* Works

A* keeps two groups of states: the **open set**, with the ones that it has found but not yet explored, and the **closed set**, with the ones already explored. For each state it knows:

  - `g`: the cost of the best path found from the start to the state
  - `h`: the heuristic, that estimates the cost from the state to the goal
  - `f = g + h`: the estimated total cost of a path that goes through the state

At each step it takes the open state with the lowest `f`, and it adds its neighbours to the open set. The search ends when it takes the goal. Without a heuristic it is the same as Dijkstra's algorithm, that explores the states in every direction. With a good one it goes straight towards the goal.

## Neighbours

`neighbours(state)` returns the states that can be reached with a move, as an array or anything else that can be iterated. For example they are the free cells next to the current one in a maze, or the boards after each valid move in a puzzle:

```julia
# from a number, add 1 or double it
neighbours(n) = [n + 1, 2n]
```

The search calls it only for the states that it explores, so there is no need to build the whole graph. Return a new state each time, and never modify one that was already returned.

## Cost

`cost(state, neighbour)` returns the cost of a move. It can't be negative or `NaN`, otherwise the search throws an `ArgumentError`. By default every move costs 1, and the best path is the one with the fewest moves.

It is faster if `cost` and `heuristic` always return the same type of number, for example both integers.

## Heuristic

`heuristic(state, goal)` estimates the cost to go from a state to the goal. It is optional, but usually it is what makes a hard problem solvable. [Heuristics](heuristics.md) explains which properties it needs, and how to make a strong one.

## Goal

By default the search ends in the state that is equal to `goal`. If the goal is a condition, use `isgoal(state, goal)`:

```julia
# any number over 1000 that is a multiple of 7
astar(neighbours, 1, nothing; isgoal = (n, _) -> n > 1000 && n % 7 == 0)
```

## Choosing the State

The search keeps the states that it has already found in a dictionary. `key` takes a state and returns what identifies it: states with equal keys count as the same one. By default it is `identity`, so the keys are the states themselves, and two different states are never confused.

Like the keys of any `Dict`, the states need `==` and `hash` to be consistent. Numbers, strings, tuples, arrays and immutable structs that only contain numbers already work without doing anything.

States with a fixed size, those where `isbitstype(typeof(state))` is true, also use less memory and make the search faster: numbers, tuples of numbers and immutable structs that only contain them. In [`astar`](@ref), [`parallel_astar`](@ref) and [`memory_bounded_astar`](@ref) they are stored only once, if there isn't a custom `key`, while [`disk_astar`](@ref) only works with these states. Strings, arrays and structs that contain them are separate objects in memory instead.

!!! warning "Structs with arrays"
    
    By default Julia compares the structs that contain arrays, and the mutable ones, by identity: two copies of the same state are different. The search would visit them again and again, and it might never end. Define both `==` and `hash` for these states.

```julia
struct PuzzleState
  board::Matrix{Int}
end

Base.:(==)(a::PuzzleState, b::PuzzleState) = a.board == b.board
Base.hash(state::PuzzleState, h::UInt) = hash(state.board, h)
```

There is nothing to pass to the search: with the default `key` the dictionary calls these functions by itself. They make a big difference: six 15 puzzles stored like this are solved in 0.1 seconds in total, while without `==` and `hash` the hardest one isn't solved in 20 seconds.

Always define `hash` with two arguments and end it with a call to another `hash`, like here. If it returns a number that isn't mixed, like a board packed in an integer, the dictionary can become extremely slow.

If the whole state fits in an integer or in a tuple, prefer it to an array: it avoids an allocation for each state. In the [15-Puzzle example](examples/15puzzle.md) this makes the search about 4 times faster.

### Custom Keys

`key` chooses when two states count as the same one. The search only continues from the first one that it finds, or from a cheaper one, so a custom `key` is useful to:

  - Merge equivalent states, for example a board and its mirror image
  - Ignore the fields that don't change what can happen next, for example a value saved to avoid computing it again
  - Use a compact key, for example a board packed in an integer
  - Put continuous positions in bins, as in the [parking example](examples/parking.md). The states of a bin aren't really equivalent, so the path isn't always the best one

For example, a knight that has to go from `(0, 0)` to `(20, 20)` can swap the two coordinates in all of its remaining moves, and still arrive in the same number of moves. So the search only needs one of `(x, y)` and `(y, x)`, and with the `neighbours` of the [Quick Start](index.md) without a heuristic it explores 1336 states instead of 2317:

```julia
result = astar(neighbours, (0, 0), (20, 20); key = p -> minmax(p...))
```

The states in the path are still the real ones, and each one is a neighbour of the previous one.

!!! warning "When it is safe to merge states"
    
    Two states can have the same key only if they have the same remaining cost to the goal, and equivalent neighbours. For a symmetry, like a mirror image, this means that:
    
      + Each move from a state matches a move with the same cost from its mirror image
      + The mirror image of the goal is the goal itself. With `(20, 13)` as the goal, the example above could find `(13, 20)` first, then ignore the goal and never end
    
    The same estimate from the heuristic is not enough: very different states can have it. If the heuristic gives different estimates to equivalent states it might no longer be consistent, so use `reopen_closedset = true`.

In the 15 puzzle, for example, the left-right mirror image doesn't work, because it moves the empty corner of the goal. The one along the diagonal does, if the tiles are also renumbered so that the solved board doesn't change.

With `key = hash` the search only keeps the hash of each state. It can be faster with big states, like arrays, and `depthfirst` uses less memory with them, but different states with the same hash are confused, and the result could be wrong. It is extremely unlikely with small states, but some versions of Julia only hash a part of the elements of arrays with 8192 or more: with a grid of 100x100 cells as the state, Julia 1.10 can fail to find a path that exists.

## Result

The search functions return a structure with these fields:

  - `status`:
    
      + `:success`: a path to the goal was found
      + `:timeout`: the time was over before the end of the search
      + `:nopath`: the search ended without finding a path to the goal
  - `path`: the states from the start to the goal. If the goal wasn't reached, the variants of A* return the path to the state with the lowest heuristic
  - `cost`: the cost of `path`. The uninformed searches compute it with your `cost` function too, but they don't try to lower it
  - `closedsetsize`: how many states were explored. Some searches explore the same state more than once, and so do all of them with `enable_closedset = false`: then it is counted each time
  - `opensetsize`: how many states were still open when the search ended

The REPL only displays a summary, with the first and the last state of the path: use `result.path` to see all of them.

[`anytime_astar`](@ref) also has a `bound`. In [`parallel_astar`](@ref), [`disk_astar`](@ref), [`memory_bounded_astar`](@ref) and [`bidirectional_astar`](@ref), when the status is `:timeout` the path can already reach the goal, but it isn't sure that it is the best one.

## Limiting the Search

  - `timeout`: the search ends after this number of seconds. It can take slightly longer
  - `maxcost`: paths with a higher cost are ignored, so the result can be `:nopath` even if there is one
  - `upperbound`: only paths that cost less than this are found, see below
  - `enable_closedset = false`: only the states that are still open are remembered. It uses less memory if states are rarely reached twice, but otherwise they are explored many times. Only consider it if the state space has no loops

### Starting from a Known Path

If you already know a path to the goal, for example from a faster algorithm or from a search with a `weight`, pass its cost as the `upperbound`. The search looks only for a cheaper one:

```julia
known = astar(neighbours, start, goal; heuristic = h, weight = 2)
better = astar(neighbours, start, goal; heuristic = h, upperbound = known.cost)
best = better.status == :nopath ? known : better
```

  - `:success` means that a cheaper path was found, and `:nopath` that there isn't any, so the known one is already the best
  - The states where `g + h` isn't lower than the bound are never stored, because they can't lead to a cheaper path. `maxcost` instead is only compared with `g`, and also accepts the paths that cost exactly as much as the limit
  - The heuristic has to be optimistic, otherwise a cheaper path could be missed. The `weight` doesn't matter, because the bound is compared with the heuristic without it. [`bidirectional_astar`](@ref) also needs a consistent heuristic, unless `reopen_closedset` is true

`astar` explores nearly the same states with or without a bound, so the gain is mostly in memory. It is high when each state has many neighbours that are much worse than the best path: in the [sequence alignment example](@ref "Saving Memory") the open set becomes 8 times smaller. It is almost nothing in the 15 puzzle, where the open states are nearly all as good as the best path. The gain in time is higher when the known path is already the best one: `idastar` skips its last iteration, that is the longest one.

If the search is too slow or doesn't fit in memory, see [Choosing an Algorithm](algorithms.md).

## Faster First Call

Julia compiles the search together with your functions the first time that you call it in a session, and this usually takes about a second or less. If your problem is in a package, run a small search at the end of its module: Julia does it while precompiling the package, and saves the compiled code.

```julia
module MyProblem

using AStarSearch

neighbours((x, y)) = [(x + 1, y), (x, y + 1), (x + 1, y + 1)]
distance(a, b) = maximum(abs.(a .- b))

solve(start, goal) = astar(neighbours, start, goal; heuristic = distance)

# compiles `solve` when the package is precompiled
solve((0, 0), (2, 2))

end
```

The small search needs the same functions, options and types as the real ones, otherwise Julia has to compile again. In a package like this one, the first call went from about 0.5 seconds to less than a millisecond.
