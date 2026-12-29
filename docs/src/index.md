# AStarSearch.jl

A collection of [state space search](https://en.wikipedia.org/wiki/State_space_search) algorithms in Julia, with [A\*](https://en.wikipedia.org/wiki/A*_search_algorithm) and its variants at the centre: weighted, anytime, iterative deepening, parallel, memory-bounded and bidirectional. The goal of the project is to bring state-of-the-art search research to Julia, behind one simple interface.

You describe the problem with a function that returns the neighbours of a state, and optionally a heuristic and a cost. The states can be of any type and are generated during the search, so the state space can be far too large to fit in memory.

## Which Algorithm to Use

| Your problem                                                             | Algorithm                                                     | Path found                                                           |
|:-------------------------------------------------------------------------|:--------------------------------------------------------------|:---------------------------------------------------------------------|
| You have a heuristic, or costs that aren't all the same: start from here | [`astar`](@ref)                                               | The best one                                                         |
| A good path is enough                                                    | [`astar`](@ref) with a `weight` greater than 1                | At most `weight` times the best cost                                 |
| The time is limited, and any path is better than none                    | [`anytime_astar`](@ref)                                       | The best one found in time, and how far from the best cost it can be |
| `astar` is too slow, and there are more threads                          | [`parallel_astar`](@ref)                                      | The best one                                                         |
| `astar` runs out of memory                                               | [`memory_bounded_astar`](@ref)                                | The best one, storing at most `maxstates` states                     |
| The same, but there is memory only for the current path                  | [`idastar`](@ref)                                             | The best one, but it's usually slower                                |
| The same, with more threads                                              | [`parallel_idastar`](@ref)                                    | The best one                                                         |
| The goal is a known state, and the heuristic is weak or missing          | [`bidirectional_astar`](@ref)                                 | The best one                                                         |
| All the moves cost the same, and there is no heuristic                   | [`breadthfirst`](@ref)                                        | One with the fewest steps                                            |
| The same, but `breadthfirst` runs out of memory                          | [`iterative_deepening`](@ref) with `enable_closedset = false` | One with the fewest steps, but it's slower                           |
| Any path is fine, no matter how long                                     | [`depthfirst`](@ref)                                          | The first one found                                                  |

All of them take the same arguments, so you can start with `astar` and swap it for another one without rewriting the problem. See [Changing the Algorithm](@ref) for the few differences, and [Implementation Details](@ref) for when each variant is a good or a bad fit. The papers behind each algorithm are in the [References](references.md).

## Understanding A* Search

A* is a pathfinding and graph traversal algorithm that finds the shortest path between nodes in a graph. It achieves better performance than traditional approaches like Dijkstra's algorithm by using heuristics to guide its search.

### Core Concepts

#### State Space Exploration

The algorithm works by exploring a state space, where:

  - Each **state** represents a configuration or position in your problem
  - **Transitions** between states are determined by your `neighbours` function
  - The goal is to find an optimal path from start state to goal state

#### How A* Works

 1. **Open Set**: Contains states to be explored, ordered by their estimated total cost
 2. **Closed Set**: Tracks already visited states to avoid cycles
 3. **Cost Function (g)**: Actual cost from start to current state
 4. **Heuristic Function (h)**: Estimated cost from current state to goal
 5. **Total Estimated Cost (f)**: f = g + h

At each step, A* selects the most promising state (lowest f value) from the open set, which guides the search toward efficient paths.

### Algorithm Properties

  - **Optimality**: If the heuristic is admissible (never overestimates) and consistent (never decreases by more than the cost of a transition), A* guarantees the optimal path. If it is only admissible, set `reopen_closedset=true` to keep the guarantee
  - **Memory Usage**: Uses a closed set to avoid revisiting states (optional in this implementation)
  - **Performance**: Efficiency depends heavily on the quality of the heuristic function

## Features

  - Generic implementation that works with any state type

  - Fully customizable components:
    
      + `neighbours` function for state space generation
      + `heuristic` function for search guidance
      + `cost` function for transition costs
  - Memory efficient with optional closed set
  - A\* and its variants, and uninformed searches, that can be swapped without rewriting the problem
  - Limits on the time and on the cost of the search
  - No dependencies

## Performance

The functions that define your problem are compiled together with the search, so exploring millions of states is practical without leaving Julia: a 15 puzzle that needs 46 moves takes 0.06 s, against 1.2 s for the fastest of the Node and Python libraries we tried. See the [comparison with Node and Python](comparison.md) for all the results and their limits, and the [15-Puzzle example](examples/15puzzle.md) for how a compact state makes the search faster.

## Installation

```julia
using Pkg
Pkg.add("AStarSearch")
```

It requires at least Julia 1.10.

## Implementation Details

### State Space Generation

The `neighbours` function is the core of state space generation. It takes a state and returns an iterable of adjacent states:

```julia
function neighbours(state)
  # Generate and return all possible next states
  # Example: for a grid, return adjacent cells
  # Example: for a puzzle, return valid moves
  return next_states
end
```

### Search Guidance

Two key functions guide the search:

 1. **Heuristic Function**

```julia
function heuristic(current, goal)
  # Estimate remaining cost to goal
  # Must be admissible (never overestimate) and consistent for optimal paths
  # Example: Manhattan distance for grid problems
  return estimated_cost
end
```

 2. **Cost Function**

```julia
function cost(current, next)
  # Actual cost of transition between states
  # Example: Distance, time, or energy required
  return transition_cost
end
```

### Using the Algorithm

Basic usage with all optional parameters:

```julia
using AStarSearch

result = astar(
  neighbours,      # State generation function
  start_state,     # Initial state
  goal_state;      # Target state
  heuristic = h,     # Optional: guide search (default: 0)
  cost = c,          # Optional: transition cost (default: 1)
  hashfn = identity, # Optional: key that identifies a state
  timeout = Inf,     # Optional: time limit
  maxcost = Inf,     # Optional: cost limit
  enable_closedset = true,   # Optional: avoid visiting states again
  reopen_closedset = false,  # Optional: needed with inconsistent heuristics
  weight = 1,        # Optional: more than 1 is faster, but less precise
)

# Result contains:
# - status: :success, :timeout, or :nopath
# - path: Array of states from start to goal/best found
# - cost: Total path cost
# - closedsetsize: Number of explored states
# - opensetsize: Remaining states to explore
```

### Important Implementation Details

#### Hash Function and State Management

The search keeps the states that it has already found in a dictionary. `hashfn` takes a state and returns its key: states with equal keys count as the same one. By default it is `identity`, so the keys are the states themselves, and two different states are never confused.

Like the keys of any `Dict`, the states need `==` and `hash` to be consistent. Numbers, strings, tuples, arrays and structs that only contain numbers already work without doing anything.

!!! warning "Structs with arrays"
    
    By default Julia compares the structs that contain arrays, and the mutable ones, by identity: two copies of the same state are different. The search would visit them again and again, and it might never end. Define both `==` and `hash` for these states.

```julia
struct PuzzleState
  board::Matrix{Int}
end

Base.:(==)(a::PuzzleState, b::PuzzleState) = a.board == b.board
Base.hash(state::PuzzleState, h::UInt) = hash(state.board, h)
```

  - Always define `hash` with two arguments and end it with a call to another `hash`, like here. If it returns a number that isn't mixed, like a board packed in an integer, the dictionary can become extremely slow
  - Don't modify a state after returning it from `neighbours`: return a new one instead

With `hashfn = hash` the search only keeps the hash of each state. It can be faster with big states, like arrays, and `depthfirst` uses less memory with them, but different states with the same hash are confused, and the result could be wrong. It is extremely unlikely with small states, but some versions of Julia only hash a part of the elements of arrays with 8192 or more: with a grid of 100x100 cells as the state, Julia 1.10 can fail to find a path that exists.

A custom `hashfn` is also useful to consider equivalent states as the same one, for example a board and its mirror image.

#### Performance vs Optimality Trade-offs

A* guarantees optimal paths when using admissible and consistent heuristics, but you can trade optimality for speed:

 1. **Weighted A\***: the heuristic is multiplied by `weight`
    
    ```julia
    # the cost is at most twice the best one
    result = astar(neighbours, start, goal; heuristic = h, weight = 2)
    ```

 2. **Early Termination**
    
      + Use `maxcost` to limit path cost
      + Set `timeout` for time-constrained searches
      + Both return best-effort paths when limits are hit, that don't reach the goal
      + [`anytime_astar`](@ref) returns instead the best path to the goal found before the `timeout`
 3. **Memory vs Speed**
    
      + `enable_closedset=true` (default): Prevents revisiting states
      + `enable_closedset=false`: Only remembers the states that are still open, so it uses less memory if states are rarely reached twice, but it may explore them multiple times
      + Consider disabling closed set for tree-like state spaces with no cycles
      + If the search doesn't fit in memory, use [`memory_bounded_astar`](@ref) or [`idastar`](@ref)

#### When to Use Parallel A*

[`parallel_astar`](@ref) splits the states among more threads: each one has its own open and closed sets. Start Julia with `julia --threads=auto`, or with the number of threads to use:

```julia
result = parallel_astar(neighbours, start, goal; heuristic = h)
```

  - **Good fit**: searches that take at least some tenths of a second, above all if `neighbours`, `heuristic` or `cost` are slow. With 4 threads on 4 cores it is about 2 times faster than `astar` on hard 15 puzzles, where expanding a state takes less than a microsecond, and 2.8 times faster if the heuristic takes 5 microseconds. Unlike `parallel_idastar`, it also works when many paths lead to the same states
  - **Bad fit**: searches that take a few milliseconds, or that don't fit in memory: it needs more than `astar`. A `weight` greater than 1 can already make the search so short that more threads don't help

The functions of the problem are called by more threads at the same time, so they have to be thread safe, and so do `==` and `hash` if your states define them. They are if they only read their arguments and constant data, like most of them. They aren't if they change something that they share:

```julia
const known = Dict{State, Int}()
# wrong: more threads change the dictionary at the same time
heuristic(state, goal) = get!(() -> slowheuristic(state, goal), known, state)

const buffer = State[]
# wrong: the array is overwritten while another thread is reading it
neighbours(state) = append!(empty!(buffer), moves(state))
```

The threads don't always expand the best state of the whole search, but the best one of their own. So they can also visit states that `astar` wouldn't reach, with a much higher estimated total cost: the functions have to work for them too, for example without overflowing. If there are infinite states and some of them can't be handled, set `maxcost`.

The cost of the path is the same each time, if the heuristic is optimistic. The path itself and the number of expanded states can change.

#### When to Use IDA*

[`idastar`](@ref) finds paths with the same cost as `astar` with a nearly constant amount of memory, by repeating a depth first search with an increasing limit on the estimated total cost. The price is visiting the same states many times:

  - **Good fit**: puzzles where every move costs the same and the heuristic is strong. See the [15-Puzzle example](examples/15puzzle.md)
  - **Bad fit**: large grids and mazes, where many paths lead to the same states, and problems where the costs are almost all different, because every limit adds just a few states. On a 100x100 maze with random costs `astar` needs 2 ms, while `idastar` doesn't finish in 3 seconds

It remembers a limited number of visited states (`tablesize`) to reduce the repeated work.

#### When to Use Parallel IDA*

[`parallel_idastar`](@ref) splits each iteration of `idastar` among more threads. Start Julia with `julia --threads=auto`, or with the number of threads to use:

```julia
result = parallel_idastar(neighbours, start, goal; heuristic = h)
```

  - **Good fit**: the same problems as `idastar`, if they take at least some milliseconds. With 4 threads on 4 cores it is about 3 times faster on hard 15 puzzles. See the [15-Puzzle example](examples/15puzzle.md)
  - **Bad fit**: problems where many paths lead to the same states, even if the ones remembered by `idastar` are enough to avoid most of the repeated visits. Each thread only remembers the states that it visited itself: on a 60x60 grid without obstacles 4 threads expand almost 4 times the states of one, and take longer

The functions of the problem have to be thread safe, like the ones for `parallel_astar`.

The cost of the path is the same each time, if the heuristic is optimistic. The path itself and the number of expanded states can change, because they depend on which thread finds a goal first.

#### When to Use Memory-Bounded A*

[`memory_bounded_astar`](@ref) is in between: it runs `astar` until it has stored `maxstates` states, then it continues from the open ones without storing any more, like `idastar`:

```julia
# 1 to 2 GB if a state is a single number
result = memory_bounded_astar(neighbours, start, goal; heuristic = h, maxstates = 10^7)
```

  - **Good fit**: puzzles with a strong heuristic, that are too hard to keep all the states in memory. The costs can also be all different. See the [15-Puzzle example](examples/15puzzle.md)
  - **Bad fit**: large grids, mazes and other problems where many paths lead to the same states, if the limit is reached long before the end of the search. On a 200x200 grid with random costs `astar` needs 0.1 seconds, while with room for half of the states it doesn't finish in 6 seconds

Set `maxstates` as high as the memory allows: if the limit isn't reached, it is the same as `astar`. On puzzles where generating a state is very fast a low limit can be even faster than `astar`, because storing a state takes longer than visiting it again.

#### When to Use Anytime A*

[`anytime_astar`](@ref) starts from a high `weight` to find a path quickly, then it lowers it to improve the path, until it is the best one or the `timeout` is over. The `bound` of the result says how far from the best cost it can be:

```julia
result = anytime_astar(neighbours, start, goal; heuristic = h, timeout = 1)
result.status == :success # as soon as a path was found
result.cost               # at most result.bound times the best cost
```

  - **Good fit**: problems with a limited time, where it is easy to find a path but hard to find the best one. See the [Pancake example](examples/pancake.md)
  - **Bad fit**: problems without paths much easier to find than the best one, such as the [Tower of Hanoi](examples/hanoi.md), or with a heuristic that is often more than the real cost, because then `bound` is not valid

Without a `timeout` it finds paths with the same cost as `astar`. In our examples it took from a third less time than `astar` to three times more.

#### When to Use Bidirectional A*

[`bidirectional_astar`](@ref) runs a search from the start and one from the goal. Each one only has to cover about half of the distance, and since the number of states usually grows very quickly with the distance, two short searches can be much cheaper than a long one:

  - **Good fit**: problems without a strong heuristic, such as the [Tower of Hanoi](examples/hanoi.md)
  - **Bad fit**: problems with a strong heuristic, that already avoids most of the states. On hard 15 puzzles with the linear conflict heuristic it is about 3 times slower than `astar`

The second search has some requirements:

  - The goal has to be a state, not a condition checked by `isgoal`
  - If some moves can't be undone, it needs to know from which states a state can be reached:

```julia
# n can become n + 1 or 2n
neighbours(n) = [n + 1, 2n]
predecessors(n) = iseven(n) ? [n - 1, n ÷ 2] : [n - 1]

bidirectional_astar(neighbours, 1, 1000; predecessors)
```

  - It estimates the cost from the start with `heuristic(start, state)`, so the heuristic should work for any goal, like the Manhattan distance. If it only works for one goal the path is still the best one, but the second search can only use the estimates towards that goal

The first path found isn't always the best one, so the search goes on until no better path can exist. The states are ordered as in BAE\* and DIBBS (see the [References](references.md)), so that with a consistent heuristic a state is never expanded twice by the same side.

#### Changing the Algorithm

All the search functions can be called with the same arguments, so it is easy to try them on the same problem. The ones that don't make sense for an algorithm are ignored, such as `heuristic` in `breadthfirst`. The only exception is `bidirectional_astar`, that doesn't accept a custom `isgoal` and needs the `predecessors` if the moves can't be undone:

```julia
for search in (astar, parallel_astar, idastar, parallel_idastar, memory_bounded_astar, anytime_astar, bidirectional_astar, breadthfirst)
  result = search(neighbours, start, goal; heuristic = h, timeout = 10)
  println(search, ": ", result.status, ", ", length(result.path))
end
```

### Heuristics from Pattern Databases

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

  - The estimate is optimistic and consistent if every move of the problem is also a move between patterns, or leaves the pattern as it is, with the same cost or a lower one
  - The table only works for the goal it was made for
  - More databases are better than one: take the highest of their costs or, if each move is counted by only one of them, their sum
  - Larger patterns give better estimates, but the table grows quickly. It is filled once, so it pays off when there are many or hard problems to solve

See the [24 puzzle](examples/24puzzle.md) for databases that can be added, and the [Rubik's Cube](examples/rubik.md) for ones that can't.

### Important Considerations

 1. **Heuristic Design**
    
      + Must be admissible (never overestimate) for optimal paths
      + Must also be consistent, unless `reopen_closedset=true`
      + More accurate heuristics generally mean faster search, see [Heuristics from Pattern Databases](@ref)
      + Use `weight` to trade optimality for speed

 2. **State Representation**
    
      + Choose state types that can be efficiently compared and hashed
      + Structs that contain arrays need both `==` and `hash`
      + If the whole state fits in an integer or a tuple, prefer it to an array: it avoids an allocation for each state (see the [15-Puzzle](examples/15puzzle.md) example)
 3. **Memory Management**
    
      + Closed set prevents cycles but uses memory
      + Can be disabled with `enable_closedset=false`
      + Consider using `maxcost` to limit search space

For detailed examples and specific use cases, check out the Examples section.
