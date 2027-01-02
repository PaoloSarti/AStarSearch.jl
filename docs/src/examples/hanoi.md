# Four-Peg Tower of Hanoi Example

A tower of discs has to be moved from the first peg to the last one. Only the disc on top of a peg can be moved, and never on top of a smaller one. With three pegs the best solution is well known. With four it is much shorter, and there is no simple rule to find the best moves.

![The best solution with 8 discs, in 33 moves](./hanoi.gif)

!!! tip "Speed"
    `astar` expands about a million states per second: with 12 discs it finds the best solution after 3,442,729 of them, in 3.3 s. `parallel_astar` expands about 2.8 million per second with 4 threads. See [Speed](../speed.md) for the computer and the other puzzles.

This puzzle is in the [puzzles package](../puzzles.md), as `Hanoi`. The complete code can be found in [`hanoi.jl`](https://github.com/PaoloSarti/AStarSearch.jl/blob/main/lib/AStarSearchPuzzles/src/hanoi.jl).

## State and Moves

The peg of each disc, from 0 to 3, takes 2 bits of an integer. A disc can be moved if there isn't a smaller one on its peg, and it can only go to pegs without smaller discs.

## Heuristic

This is a small example of a **pattern database**: a table with the exact number of moves of a simpler problem, computed once before the search. With few discs, a breadth first search from the goal finds the moves needed from every state.

The table has an entry for each of the 4^n states of n discs, so the discs are split in groups, that are two up to 20 discs: the 8 smallest ones, then up to 12 in each of the others. The moves of a group are at least the ones needed if the others didn't exist, and each move belongs to only one group, so the numbers can be summed and the result is still optimistic.

## Solving the Puzzle

Any search function of the package can be used, just by passing it as an argument:

```julia
using AStarSearch, AStarSearchPuzzles

solve(Hanoi(8)).cost # 33
solve(Hanoi(8), anytime_astar).cost # 33
solve(Hanoi(8), bidirectional_astar).cost # 33
```

## Choosing the Algorithm

Many different sequences of moves lead to the same states, and there are no quick solutions far from the best one. This makes it a bad fit for some of the alternatives to `astar`:

  - [`anytime_astar`](@ref) expands about twice the states of `astar` to be sure that the path is the best one. With 12 discs it doesn't find any path in a second, while `astar` needs about 4 seconds to find the best one
  - [`idastar`](@ref) visits the same states over and over: with 10 discs `astar` needs less than 0.1 seconds, `idastar` more than 2
  - [`memory_bounded_astar`](@ref) has the same problem after it has stored `maxstates` states: with 12 discs and a limit of 100,000 it doesn't find the path in 6 seconds. It is the same as `astar` if the limit isn't reached

| Discs | Moves | States expanded by `astar` | States expanded by `anytime_astar` |
|:----- |:----- |:-------------------------- |:---------------------------------- |
| 8     | 33    | 6,681                      | 11,594                             |
| 9     | 41    | 13,927                     | 25,542                             |
| 10    | 49    | 56,739                     | 161,930                            |
| 11    | 65    | 575,582                    | 1,061,551                          |

The start and the goal are both known and every move can be undone, so [`bidirectional_astar`](@ref) can search from both sides. It doesn't even need the heuristic, that is the hardest part of this example to write:

```julia
solve(Hanoi(12), bidirectional_astar; heuristic = defaultheuristic).cost # 81
```

| Discs | Moves | `astar`, no heuristic | `astar`, pattern databases | `bidirectional_astar`, no heuristic |
|:----- |:----- |:--------------------- |:-------------------------- |:----------------------------------- |
| 8     | 33    | 65,532                | 6,681                      | 11,035                              |
| 9     | 41    | 262,139               | 13,927                     | 32,887                              |
| 10    | 49    | 1,048,570             | 56,739                     | 79,507                              |
| 11    | 65    |                       | 575,582                    | 394,363                             |
| 12    | 81    |                       | 3,442,729                  | 1,418,174                           |

These are the expanded states. With 12 discs the bidirectional search takes less than half of the time of `astar`, even without the pattern databases. Using them in the bidirectional search too saves about 20% of the states with 12 discs, but it isn't better with 10.
