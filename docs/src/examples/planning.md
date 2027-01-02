# Planning Example

A planner solves any problem that is described by facts, such as "block 1 is on the table", and by actions, such as "pick up block 1", that need some facts and change others. The plan is the cheapest sequence of actions that makes all the facts of the goal true.

![The best plan to move the blocks from two towers to two others](./planning.gif)

!!! tip "Speed"
    `astar` expands about 2,700 states per second, because the heuristic does most of the work, but it needs very few of them: 2,651 for a problem with 3 cities and 6 packages, in 1 s. `parallel_astar` expands about 8,800 per second with 4 threads. See [Speed](../speed.md) for the computer and the other puzzles.

There is nothing about a specific problem in the search. Even the heuristic, the hardest part to write in the other examples, is computed from the actions.

This puzzle is in the [puzzles package](../puzzles.md), as `Planning`. The complete code can be found in [`planning.jl`](https://github.com/PaoloSarti/AStarSearch.jl/blob/main/lib/AStarSearchPuzzles/src/planning.jl). It is a small example: for a complete planner, that reads problems written in the PDDL language, see [SymbolicPlanners.jl](https://github.com/JuliaPlanners/SymbolicPlanners.jl).

## Describing a Problem

An action has the facts that it needs, the ones that it adds and the ones that it removes:

```julia
struct Action
  name::String
  needs::Vector{String}
  adds::Vector{String}
  removes::Vector{String}
  cost::Int
end
```

For example, this is how to take block 3 from the top of block 2:

```julia
Action(
  "take 3 from 2",
  ["3 on 2", "3 is clear", "hand is empty"], # needs
  ["holding 3", "2 is clear"],               # adds
  ["3 on 2", "3 is clear", "hand is empty"], # removes
)
```

The module `AStarSearchPuzzles.PlanningPuzzle` has functions that write all the actions of three classic problems:

  - `blocks`: towers of blocks to rearrange, moving one block at a time
  - `logistics`: packages to deliver to other cities, with a truck in each city and a plane between the airports. A flight costs more than the other actions
  - `gripper`: a robot with two hands, that brings some balls to another room

## State Representation

A state is the set of the facts that are true. With one bit for each fact it fits in an integer, so most of the operations on it are a single instruction:

```julia
const Facts = UInt128

const MAXFACTS = 127

factbit(fact) = one(Facts) << (fact - 1)

hasfacts(facts::Facts, others::Facts) = facts & others == others
```

`Planning` gives a number to each fact, and turns the lists of facts of the actions into bits too. The goal only has the facts that matter, the others can be either true or false. So `isgoal` isn't `==`, but `hasfacts`.

## Moves

```julia
applyaction(action, state::Facts) = (state & ~action.removes) | action.adds

nextfacts(problem, state) = [
  applyaction(action, state) for action in problem.actions if hasfacts(state, action.needs)
]
```

The path is made of states, while a plan is made of actions. `findaction` finds the cheapest action between two states, and it is used for the `cost` too.

## Heuristic

The idea is to ignore a rule, as usual: imagine that the actions never remove facts, so a block could be in more places at once. The best plan of this easier problem is optimistic, but it would still take too long to find for each state.

The **landmark cut** heuristic, or LM-cut, finds groups of actions such that every plan has to use at least one action of the group. For example, if a package has to leave a city, one of the actions that load it on the plane is needed. The cheapest action of each group is added to the estimate, and its cost is subtracted from all the group, so that no cost is counted twice:

```julia
# The goal is always the one of the problem
function (heuristic::LMCut)(state::Facts, goal = nothing)
  actioncosts = copy(heuristic.costs)
  total = 0.0
  while true
    costs, hardest = factcosts(heuristic, state, actioncosts)
    # some facts can't become true even if nothing is ever removed
    costs[GOALFACT] == UNREACHED && return Inf
    costs[GOALFACT] == 0 && return total
    group = landmark(heuristic, state, actioncosts, hardest)
    cheapest = minimum(i -> actioncosts[i], group)
    total += cheapest
    # this part of the costs is already counted
    for i in group
      actioncosts[i] -= cheapest
    end
  end
end
```

The groups come from the facts:

 1. `factcosts` finds for each fact a cost to make it true that is never too high: an action has to wait for its most expensive fact, and the other ones are considered free
 2. `landmark` starts from the goal and goes back through the actions that by now cost nothing, looking only at the most expensive fact of each one. All the plans have to enter this area, and the actions that do it are the group
 3. It ends when the goal costs nothing. If the goal can't be reached the estimate is `Inf`, and the search [ignores the state](@ref "Dead Ends")

## Solving a Problem

LM-cut is optimistic but [not consistent](@ref "When the Heuristic Isn't Consistent"), so `reopen_closedset` is needed to be sure to find the best plan:

```julia
heuristic(problem::Planning) = LMCut(problem)

options(problem::Planning) = (;
  cost = (from, to) -> findaction(problem, from, to).cost,
  isgoal = hasfacts,
  reopen_closedset = true,
)
```

```julia
using AStarSearch, AStarSearchPuzzles
using AStarSearchPuzzles.PlanningPuzzle: blocks

problem = blocks([[1, 2, 3], [4, 5]], [[5, 1, 4], [3, 2]]) # towers, from the bottom
moves(problem, solve(problem).path)
# take 3 from 2
# put 3 on the table
# take 2 from 1
# put 2 on 3
# ...
```

The heuristic takes much longer than the ones of the puzzles, tens of microseconds, but it avoids nearly all the states. These are the expanded states and the times:

| Problem                                | Cost | No heuristic              | LM-cut          |
|:-------------------------------------- |:---- |:------------------------- |:--------------- |
| 7 blocks                               | 14   | 32,079, 0.03 s            | 51, 0.01 s      |
| 8 blocks                               | 12   | 220,114, 0.4 s            | 58, 0.01 s      |
| 10 blocks                              | 18   | not found in 8 s          | 509, 0.15 s     |
| Logistics, 2 cities and 6 packages     | 18   | 52,749, 0.1 s             | 26, 0.004 s     |
| Logistics, 3 cities and 5 packages     | 27   | 223,537, 0.7 s            | 35, 0.01 s      |
| Logistics, 3 cities and 6 packages     | 37   | not found in 8 s          | 2,563, 1 s      |

The other searches can be used too. On the last problem of the table:

```julia
solve(problem, parallel_astar)                         # 0.4 s with 4 threads
solve(problem; weight = 2, reopen_closedset = false)   # 0.04 s, the plan costs 39
```

[`parallel_astar`](@ref) is a good fit because the heuristic is slow. [`idastar`](@ref) isn't: the same facts can be reached with the actions in many different orders, and it doesn't finish in 6 seconds. [`bidirectional_astar`](@ref) can't be used, because the goal isn't a complete state.

## Merging Equivalent States

In the gripper problem the heuristic barely helps. The balls are all the same, but for the search they are different: with 12 of them there are 924 ways to choose the first 6 to bring, and all of them are on a best path.

Only the number of balls in each room and hand matters, and that can be the [`key`](@ref "Custom Keys") of the search:

```julia
function ballcounts(problem::Planning)
  select(suffix) = reduce(
    |,
    factbit(i) for (i, fact) in enumerate(problem.facts) if
    startswith(fact, "ball") && endswith(fact, suffix);
    init = zero(Facts),
  )
  places = map(select, ("in 1", "in 2", "left hand", "right hand"))
  others = ~reduce(|, places)
  return state -> (map(balls -> count_ones(state & balls), places), state & others)
end
```

```julia
problem = gripper(12)
solve(problem; heuristic = defaultheuristic, key = ballcounts(problem))
```

| Balls | Cost | No heuristic   | LM-cut        | No heuristic, merged states |
|:----- |:---- |:-------------- |:------------- |:--------------------------- |
| 4     | 11   | 251            | 107           | 30                          |
| 8     | 23   | 11,772         | 10,534        | 62                          |
| 12    | 35   | 376,824        | 372,608       | 94                          |

These are the expanded states.

## References

  - Helmert, M. and Domshlak, C. (2010). [Landmarks, Critical Paths and Abstractions: What's the Difference Anyway?](https://doi.org/10.4230/DagSemProc.09491.3). Dagstuhl Seminar Proceedings 09491. First presented at ICAPS 2009
  - Helmert, M. (2006). [The Fast Downward Planning System](https://doi.org/10.1613/jair.1705). Journal of Artificial Intelligence Research 26, 191-246

Helmert and Domshlak introduce LM-cut. Fast Downward is a planner based on heuristic search, that inspired this example.
