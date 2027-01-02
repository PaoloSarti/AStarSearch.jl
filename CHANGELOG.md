# Changelog

All notable changes to this project will be documented in this file.

The format is based on [Keep a Changelog](https://keepachangelog.com/en/1.0.0/),
and this project adheres to [Semantic Versioning](https://semver.org/spec/v2.0.0.html).

## [0.12.1](https://github.com/PaoloSarti/AStarSearch.jl/compare/v0.12.0...v0.12.1) - 2027-01-02

Mostly documentation, new puzzles and small fixes. The changes to `AStarSearchPuzzles` listed here aren't in its version 0.1.0, they will be in the next one: until then, install it from the repository.

### Added

  - `AStarSearchPuzzles`: `Parking`, a car that parks between others, also in reverse, with a page in the documentation. Its positions are continuous, and the `key` puts them in bins like in the Hybrid A\* algorithm
  - `AStarSearchPuzzles`: `Knight(start, goal)`, the knight on an infinite chessboard of the quick start, with a page in the documentation
  - `AStarSearchPuzzles`: a puzzle with moves that can't be undone can define `predecessors(puzzle, state)`, that `solve` passes to `bidirectional_astar`
  - `AStarSearchPuzzles`: `Rover` can move in more directions (`reach`), and search again on a finer grid only around a path that is already known, with `Rover(puzzle, path)`. After 5 launches its path is as fast as the one of an optimizer, in a tenth of the time
  - The documentation has more pictures, such as the solution of each puzzle and how the algorithms explore a grid, and a page with the [speed](https://paolosarti.github.io/AStarSearch.jl/dev/speed/) of each puzzle: how many states it needs, and how many are expanded in a second

### Changed

  - `closedsetsize` is the number of expanded states also with `enable_closedset = false`. Before, it was 0 in some of the search functions
  - A `weight` that is infinite, and a `maxcost` or a `timeout` that is `NaN`, throw an `ArgumentError`. Before, most searches returned `:nopath` with the first one, and ignored the others
  - The documentation explains that `bidirectional_astar` can return `:nopath` when a move can't be undone and `predecessors` is missing
  - `AStarSearchPuzzles`: `Rover` doesn't accept a start or a goal in a rock, and `Planning` a goal without facts. A `Planning` problem can have no actions

### Fixed

  - `disk_astar` never ended, and ignored the `timeout`, with a `weight` of 0 and a heuristic that is infinite in the start
  - `AStarSearchPuzzles`: `solve(Alignment(sequences), bidirectional_astar)` always returned `:nopath`
  - `AStarSearchPuzzles`: the heuristic of `Hanoi` needed several minutes or all the memory with more than about 22 discs, now it takes some seconds up to 32

## [0.12.0](https://github.com/PaoloSarti/AStarSearch.jl/compare/v0.11.0...v0.12.0) - 2027-01-01

Nothing breaks: the code written for 0.11 works without changes. Packages that depend on this one have to allow 0.12 in their `[compat]`, because before 1.0 Julia treats it as a breaking version.

### Added

  - `AStarSearchPuzzles`, a separate package in `lib/AStarSearchPuzzles`: all the puzzles and the other problems that were examples to copy can be loaded and solved with `solve(puzzle, algorithm)`. `showstate(puzzle, state)` displays a state, that is often packed in a number, in a readable way
  - `disk_astar`, that keeps the states in files instead of in memory, to run for hours or days with a limit on the memory (`maxmemory`). It uses more threads and finds paths with the same cost as `astar`. On the alignment of 10 proteins with a gap penalty of 3 it finds the best one in 87 minutes with 2.6 GB, while 14 GB aren't enough for `parallel_astar`
  - Planning example: a small planner for any problem described by facts and actions, with a heuristic (LM-cut) computed from the actions. It solves blocks world, logistics and gripper
  - Path smoothing example: `astar` finds the path of a rover on a grid, and an optimizer of Metaheuristics.jl makes it smooth and faster
  - `upperbound` argument in all the search functions: the cost of a path that is already known. The search only looks for cheaper ones, and ignores the states where the cost plus the heuristic isn't lower than the bound. On the alignment of 8 proteins the open set becomes 8 times smaller. `maxcost` works as before
  - Sokoban example: the solution with the fewest pushes, with a heuristic that also finds the states where the level is already impossible
  - Sequence alignment example: the best alignment of up to 8 proteins, with a heuristic made of exact alignments of three of them

### Changed

  - The guide explains how each algorithm works, and the uninformed searches have their own sections
  - The REPL and the notebooks display the result of a search as a short summary, with only the first and the last state of the path. The whole path is still in `result.path` and in the output of `print` and `repr`
  - `astar`, `parallel_astar` and `memory_bounded_astar` recognize the known states with a more compact table, when the states have a fixed size (such as numbers, tuples and structs of them) and there is no custom `key`. The larger the states, the higher the gain: on a hard 15 puzzle with states of 72 bytes `astar` uses 3.2 GB instead of 5.7 GB and is 1.5 times faster. Most of the other searches are 5-20% faster, while on dense graphs, where nearly all the neighbours are already known, they can be 5% slower

### Fixed

  - `parallel_astar` kept all the message buffers that it used until the end of the search, and they could take more memory than the states. On the alignment of 8 proteins with a gap penalty of 3 it used 13 GB after 45 seconds without a result, now it finds the best one in a minute with 4 GB

## [0.11.0](https://github.com/PaoloSarti/AStarSearch.jl/compare/v0.10.1...v0.11.0) - 2026-12-30

### Changed

  - The `hashfn` argument of all the search functions is now called `key`, because it chooses when two states count as the same one. The old name still works, but it is deprecated
  - **Breaking**: the default `key` (the old `hashfn`) of all the search functions is `identity` instead of `hash`. The keys are the states themselves, like in a `Dict`, so two different states are never confused. Before, states with the same hash counted as the same one: on Julia 1.10, that only hashes a part of the elements of big arrays, `astar` could miss a path on a grid of 100x100 cells. What to check when upgrading:
    
      + Structs that contain arrays, and mutable structs, need both `==` and `hash`. If they only define `hash`, equal states are no longer recognized and the search might not end
      + A custom `hash` should have two arguments and end with a call to another `hash`, like `hash(value, h)`. The one in the 15-puzzle example didn't, and with the new default it would be extremely slow: if you copied it, update it
      + States that are numbers are as fast as before or slightly faster, small arrays and tuples take 20-40% more time. `key = hash` brings back the previous behaviour

  - **Breaking**: `breadthfirst`, `depthfirst` and `iterative_deepening` throw an error if they don't know the name of an argument, like the other search functions. Before, they silently ignored it, even if it was a typo. They still accept all the arguments of `astar`, but not the ones that only other functions have, such as `ntasks`
  - **Breaking**: `breadthfirst`, `depthfirst` and `iterative_deepening` return an `AStarResult`, like the other search functions, with the `cost` of the path. `UninformedSearchResult` is a deprecated name of the same type. This only matters if you create one yourself or use `UninformedSearchResult{State}` as the type of a field or of the elements of an array
  - **Breaking**: `breadthfirst`, `depthfirst` and `iterative_deepening` respect `maxcost`, that they used to ignore. They call `cost` for every move that they try, not only for the ones in the path
  - **Breaking**: states with an infinite heuristic are ignored by all the variants of A\*, not only by some of them. Before, `astar` and `anytime_astar` explored them last, and never ended if they were infinitely many
  - **Breaking**: `AStarNode` and `reconstructpath` are no longer exported, because they are internal and no function returns a node
  - The torus example makes its tables with `PatternDatabase`
  - `bidirectional_astar` is 15-30% faster on Julia 1.13 and up to twice as fast on Julia 1.10
  - The README is shorter, with a quick start, and the documentation has a guide with separate pages on how to define a problem, choose an algorithm and find a heuristic
  - The documentation explains when it is safe to merge equivalent states with a `key`

### Fixed

  - `bidirectional_astar` finds the best path also if the `key` merges equivalent states. Before, it could return a worse one
  - `astar`, `memory_bounded_astar` and `bidirectional_astar` could return `:nopath` with a `maxcost` and a `weight` greater than 1, or a heuristic that isn't consistent, even if there was a path within the limit
  - `anytime_astar` could return a wrong path when both `cost` and `heuristic` returned small integers, like `UInt8` or `Int32`, because their sum overflowed. Now all the variants of A\* use at least `Int64` for the costs, whatever the type of the `weight` is
  - Costs that are negative or `NaN`, a `NaN` heuristic and a `weight` that is negative or `NaN` throw an `ArgumentError`. Before, the result could be wrong without any warning, or the search could ignore the `timeout` and never end
  - `bidirectional_astar` accepts `isgoal = ==`, and `iterative_deepening` accepts `maxdepth = Inf`
  - The uninformed searches convert the neighbours to the type of the start, like the other search functions, instead of throwing an error

### Added

  - `parallel_astar`, that splits the states of `astar` among more threads (HDA\*). With 4 threads on 4 cores it is about 2 times faster on hard 15 puzzles, and more when the functions of the problem are slow. They have to be thread safe
  - `parallel_idastar`, that splits the search of `idastar` among more threads. With 4 threads on 4 cores it is about 3 times faster on hard 15 puzzles. The functions of the problem have to be thread safe
  - `PatternDatabase`, to compute a strong heuristic from a simplified version of a problem, with `permutationindex` and `permutationcount` for the puzzles where the pieces change place
  - 24 puzzle and Rubik's Cube, as examples, tests and benchmarks

## [0.10.1](https://github.com/PaoloSarti/AStarSearch.jl/compare/v0.10.0...v0.10.1) - 2026-12-29

### Added

  - `bidirectional_astar`, that searches from the start and from the goal at the same time and finds paths with the same cost as `astar`. Without a good heuristic it expands far fewer states: on 15 puzzles shuffled with 50 random moves and no heuristic it is more than 100 times faster. It needs a goal state instead of a condition and, if the moves can't be undone, a `predecessors` function
  - `memory_bounded_astar`, that runs `astar` until it has stored `maxstates` states and then continues without storing more. It finds paths with the same cost as `astar`, and it is much faster than `idastar`
  - Documentation page with the papers behind each algorithm, also cited in the docstrings

### Changed

  - The README and the documentation present the package as a collection of state space search algorithms, with a table of which one to use when

## [0.10.0](https://github.com/PaoloSarti/AStarSearch.jl/compare/v0.9.1...v0.10.0) - 2026-12-29

### Added

  - `anytime_astar`, that quickly finds a path and improves it until it is the best one or the `timeout` is over. The `bound` of its result says how far from the best cost it can be
  - `weight` parameter for `astar` and `idastar`, to find a path faster with a cost at most `weight` times the best one
  - `idastar` accepts `enable_closedset` and `reopen_closedset`, so that all the search functions can be called with the same arguments
  - Pancake sorting and four-peg Tower of Hanoi, as examples, tests and benchmarks
  - Documentation page with the related Julia packages

### Changed

  - Requires at least Julia 1.10. The previous versions were already not supported, even if `Project.toml` allowed them
  - `astar` and `anytime_astar` use their own heap for the open set, made for the way they add and remove states: about 5-10% faster on the 15 puzzle and 20-30% on Collatz. When more paths have the same cost, a different one can be returned
  - The package has no dependencies: DataStructures.jl is no longer needed

## [0.9.1](https://github.com/PaoloSarti/AStarSearch.jl/compare/v0.9.0...v0.9.1) - 2026-12-29

### Added

  - `idastar`, an implementation of IDA\* that finds paths with the same cost as `astar` with a nearly constant amount of memory. It is slower, so it is meant for searches that don't fit in memory
  - The 15-puzzle benchmarks also run `idastar`
  - Linear conflict heuristic in the 15-puzzle example and benchmarks: on boards shuffled with 1000 random moves `astar` is about 7 times faster than with the previous heuristic, and `idastar` about 9 times
  - The comparison with Node and Python uses linear conflict in every language, and has two harder 15 puzzles with 56 and 62 moves
  - The torus example stores the grid in a single integer and uses pattern tables as heuristic: with a 10 s timeout it solves ten grids out of ten scrambled with 100 moves, instead of two

## [0.9.0](https://github.com/PaoloSarti/AStarSearch.jl/compare/v0.8.0...v0.9.0) - 2026-12-28

### Changed

  - `astar` is much faster on large state spaces: 15-puzzles that need 40 to 46 moves are solved 10 to 300 times faster
    
      + Finding a cheaper path to an open state no longer reorders the whole open set
      + Nodes are stored in a single vector instead of being allocated one by one, which nearly removes the time spent in garbage collection
  - When more states have the same estimated total cost, `astar` expands the one that is further from the start first. The cost of the path is the same with a consistent heuristic, but a different path with that cost can be returned
  - The `parent` field of `AStarNode` is now an index in the vector of nodes, 0 for the start, and `AStarNode`s can no longer be compared with `isless`. This only matters if you used `AStarNode` directly, since `astar` doesn't return it

### Added

  - 15-puzzle benchmarks, and a script to count how many shuffled puzzles are solved before a timeout
  - Dense graph benchmarks, and a comparison with Node and Python libraries on Collatz, the 15 puzzle and dense graphs

## [0.8.0](https://github.com/PaoloSarti/AStarSearch.jl/compare/v0.7.0...v0.8.0) - 2026-12-28

### Added

  - `reopen_closedset` parameter for `astar`, to guarantee the best path with heuristics that are optimistic but not consistent (disabled by default)

### Fixed

  - `breadthfirst` and `depthfirst` no longer expand the same state many times when it is reached from different paths, which made `breadthfirst` exponentially slow
  - `iterative_deepening` always finds a path with the minimum number of steps, and `iterative_deepening` and `depthfirst` no longer miss paths within `maxdepth`
  - `iterative_deepening` returns `:nopath` when there are no more states to explore, instead of continuing up to `maxdepth`
  - `astar` accepts `cost` and `heuristic` functions returning different numeric types, such as a floating point cost with the default heuristic

### Removed

  - `astar` no longer accepts unknown keyword arguments — passing `maxdepth` (removed in 0.6.0) now raises a `MethodError` instead of being silently ignored

## [0.7.0](https://github.com/PaoloSarti/AStarSearch.jl/compare/v0.6.2...v0.7.0) - 2025-10-25

### Changed

  - Requires at least Julia 1.6

## [0.6.0](https://github.com/PaoloSarti/AStarSearch.jl/compare/v0.5.0...v0.6.0) - 2025-10-24

### Removed

  - Removed `maxdepth` parameter to improve memory usage, as `maxcost` is more powerful

## [0.5.0](https://github.com/PaoloSarti/AStarSearch.jl/compare/v0.4.0...v0.5.0) - 2025-10-24

### Removed

  - Removed `AbstractAStarSearch` base struct - the `astar` function is now the only supported interface by this package

## [0.4.0](https://github.com/PaoloSarti/AStarSearch.jl/compare/v0.3.0...v0.4.0) - 2025-10-24

### Changed

  - Changed base `astar` API to require `neighbours` function as first argument
  - Changed second and third arguments to be starting state and goal state
  - Made `heuristic`, `cost`, and `isgoal` functions optional keyword arguments
  - Updated all functions to expect 2 arguments (current state and goal/next state for `cost` function)
  - Renamed main method from `search` to `astar` in subtyping API

## [0.3.0](https://github.com/PaoloSarti/AStarSearch.jl/releases/tag/v0.3.0) - 2025-10-24

### Changed

  - Introduced more strict type checking, requiring uniformity of types between cost and heuristics to improve performance
    
      + By default, cost is `Int64`, so float heuristics need to be adjusted
      + Either provide a cost function that returns a float, or cast the heuristic to `Int64`
