# Heuristics

A heuristic estimates the cost to go from a state to the goal. The closer it is to the real cost, the fewer states the search has to explore, and a better heuristic often pays off more than a different algorithm: on ten hard [15 puzzles](examples/15puzzle.md) a stronger one makes `astar` about 7 times faster.

## What Makes a Good Heuristic

  - **Optimistic** (or admissible): it is never more than the real cost. All the algorithms need it to be sure to find the best path
  - **Consistent**: with a move it never decreases by more than the cost of the move. A heuristic that is consistent, and 0 in the goal, is also optimistic
  - **Fast**: it is called for every new state, so an estimate that is slightly better but much slower might not be worth it

A common way to find an optimistic heuristic is to ignore some of the rules. For example the Manhattan distance is the exact number of moves of a sliding puzzle where the tiles can overlap.

If more heuristics are optimistic, the highest one is too. Their sum usually isn't, unless each move is counted by only one of them.

### Dead Ends

If you know that the goal can't be reached from a state, return `Inf`: all the variants of A* ignore that state, while the uninformed searches don't use the heuristic. Don't use `typemax(Int)`, because adding a cost to it gives a negative number, and those states would be explored first. The heuristic can return `Inf` for some states and integers for the others, but then the cost of the path is a floating point number. In [Sokoban](examples/sokoban.md) finding the dead ends makes the search many times faster, even without an estimate of the cost.

### When the Heuristic Isn't Consistent

`astar` explores each state once by default, and if the heuristic is optimistic but not consistent it might not find the best path. Set `reopen_closedset = true` to visit a state again when a cheaper path to it is found. [`memory_bounded_astar`](@ref) and [`bidirectional_astar`](@ref) need it too, while the other variants of A* don't.

### When the Heuristic Can Overestimate

There is no guarantee on the cost of the path anymore. If you only want a faster search, don't multiply the heuristic by hand: use the `weight` argument instead, that keeps the cost under control (see [Weighted A*](algorithms.md#Weighted-A*)).

## Heuristics from Pattern Databases

If it is hard to find a good heuristic by hand, a [`PatternDatabase`](@ref) can compute one. Ignore some details of the state, so that there are few enough of them to compute the exact cost for all, and use that cost as the estimate for the complete state:

```julia
# where two of the pieces of a puzzle with 16 places are, instead of the whole state
pattern(state) = (place(state, 1), place(state, 2))

database = PatternDatabase(
  patternmoves,       # the neighbours of a pattern
  pattern(goal);
  index = places -> permutationindex(places, 16), # position of a pattern in the table
  size = permutationcount(2, 16),                 # entries of the table
)

heuristic(state, goal) = database(pattern(state))
```

**How it works**: a search starts from the pattern of the goal and goes backwards, from each pattern to the ones that can reach it, until it has found them all. It expands them from the cheapest (it is Dijkstra's algorithm), and writes the cost of each one in the table, in the position given by `index`. During the search on the complete problem, an estimate is then only a read from the table. If the moves can't be undone, going backwards needs the `predecessors` too.

  - The estimate is optimistic and consistent if every move of the problem is also a move between patterns, or leaves the pattern as it is, with the same cost or a lower one
  - The table only works for the goal it was made for
  - More databases are better than one: take the highest of their costs or, if each move is counted by only one of them, their sum
  - Larger patterns give better estimates, but the table grows quickly. It is filled once, so it pays off when there are many or hard problems to solve

If the problem is described by facts and actions, the [planning example](examples/planning.md) computes a heuristic from the actions, without knowing anything else about the problem.

If the cost is a sum of parts, solving some of the parts alone can also give a heuristic, without a `PatternDatabase`: the [sequence alignment](examples/alignment.md) uses the exact costs of three sequences at a time.

See the [24 puzzle](examples/24puzzle.md) for databases that can be added, and the [Rubik's Cube](examples/rubik.md) for ones that can't.
