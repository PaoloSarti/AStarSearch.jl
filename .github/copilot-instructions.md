<!-- Copilot instructions for AStarSearch.jl -->
# AStarSearch.jl — Guidance for AI coding agents

This repository is a collection of state space search algorithms in Julia, with A* and its variants at the centre. The README and the docs home page both have a table of which algorithm to use when: keep them aligned, like the quick start. The details of each algorithm are in `docs/src/algorithms.md` and in the docstrings, not in the README. Use these short, concrete rules so you can be productive without prior context.

  - Primary entry points: `src/AStarSearch.jl` (module), `src/a_star.jl` (`astar`), `src/parallel_a_star.jl` (`parallel_astar`), `src/ida_star.jl` (`idastar`), `src/parallel_ida_star.jl` (`parallel_idastar`), `src/memory_bounded_a_star.jl` (`memory_bounded_astar`), `src/disk_a_star.jl` (`disk_astar`), `src/anytime_a_star.jl` (`anytime_astar`), `src/bidirectional_a_star.jl` (`bidirectional_astar`), and `src/uninformed_search.jl` (`depthfirst`, `breadthfirst`, `iterative_deepening`). Look at `src/common.jl` for default helpers (`defaultheuristic`, `defaultcost`, `reconstructpath`).

  - Big picture: the package exports a single generic API: astar(neighbours, start, goal; ...). The algorithm is state-agnostic — callers pass in `neighbours` (state -> iterable), optional `heuristic(state, goal)`, `cost(state, neighbour)`, and `key(state)`. Tests show composite-state examples (15-puzzle) where custom `==` and `hash(::State, ::UInt)` are important for correctness and performance.
  - Data flow and types:
    
      + `neighbours(state)` yields adjacent states (arrays or iterables).
      + `astar` uses `AStarNode{TState, TCost}` where `TCost<:Number`; `TCost` starts as the type of the start heuristic and the search restarts with a wider type (`WidenCost`) if `cost` or `heuristic` return values that don't fit in it.
      + `key` returns the key of a state, by default the state itself (`identity`). Structs that contain arrays need both `==` and `hash(state, h::UInt)`: see the 15-puzzle board in the tests.
  - Important implementation details to preserve when editing code:
    
      + The open set is a heap of `OpenEntry` (`OpenHeap` in `src/heap.jl`), ordered by `f = g + h` and then by higher `g`. When a cheaper path to an open node is found a new entry is pushed, and the outdated one is skipped when popped (its `g` differs from the one of the node).
      + Nodes are stored inline in the `nodes` vector and refer to their parent by index: don't allocate an object for each node, garbage collection would dominate on large searches.
      + `indexes` maps `key(state)` -> index in `nodes`, for both open and closed nodes (`closed` tells them apart).
      + The algorithm tracks `best_index` and `best_heuristic` to return a best-effort path on timeout or no-path.
      + `maxcost` and `upperbound` are together in `CostLimits` (`src/common.jl`). The bound is compared with `g + h`, where `h` is without the `weight`, only when a state is found for the first time: a cheaper path to a known state is always within it. Like `maxcost`, it needs the ignored paths of `_reopen!`.
  - Tests & developer workflows:
    
      + Run tests with the package environment: `julia --project=. -e "using Pkg; Pkg.test()"` (this runs `test/runtests.jl`). Tests use `Aqua` and `JuliaFormatter` checks; CI runs the same via `.github/workflows/ci.yml`.
      + Example problems are in `test/15puzzle.jl` and `test/maze.jl`. Use them as canonical examples of how to implement `neighbours`, `heuristic`, and `hash` for composite states.
  - Conventions and patterns:
    
      + API-first, generic functions: prefer adding functionality by keeping the same astar signature and adding optional keyword args.
      + Avoid changing exported function signatures; if needed, add new optional keyword args and deprecation warnings.
      + `enable_closedset` defaults to true in all functions. The uninformed searches also store the depth and the cost of the closed states, to expand them again when `maxdepth` or `maxcost` could have cut the paths after them. `astar` reopens closed states only with `reopen_closedset = true` (needed with inconsistent heuristics, slow with inflated ones).
      + All the search functions accept the same arguments, so that they can be swapped: keep it so when adding one or an argument, and add them to `test/collatz.jl` ("all algorithms ...").
      + Every search function cites its papers in the docstring, in `docs/src/references.md` and in the README. Check each citation at the source, and write where the implementation is different from the paper.
      + The exception is `bidirectional_astar`, that throws an error if `isgoal` is not `==` and has a `predecessors` argument.
  - Common pitfalls and how to fix them:
    
      + Mismatched numeric types: `heuristic` and `cost` can return different numeric types, but type stable functions returning the same type avoid restarting the search (tests assume integer costs by default). If changing defaultcost/defaultheuristic, update tests accordingly.
      + Structs that contain arrays are compared by identity: add or recommend both `==` and `Base.hash(::YourState, h::UInt)` (see `test/15puzzle.jl`). The hash must end with a call to another `hash`: the states are the keys of a `Dict`, and a number that isn't mixed makes it extremely slow.
  - When editing tests/examples, follow existing style in `test/runtests.jl`: use `include("file.jl")` inside the testset, and preserve use of `Aqua` checks for project consistency.
  - Quick file pointers (examples):
    
      + `test/15puzzle.jl` — composite state type, custom `==` and `Base.hash`, `neighbours` via `availablemoves`/`nextstates`, non-trivial heuristic (`heuristicmanhattanandswaps`). Use as canonical example for new problems.
      + `lib/AStarSearchPuzzles/src/packedboard.jl` — 15-puzzle board packed in a UInt64, with the linear conflict heuristic. It is also included by the benchmarks and by the tests of the main package, so it can't depend on the rest of the puzzles.
      + `test/maze.jl` — simple CartesianIndex-based neighbours and Manhattan heuristic.
      + `lib/AStarSearchPuzzles/src/puzzle24.jl` and `lib/AStarSearchPuzzles/src/rubik.jl` — pattern databases, that are added in the first one while the second takes the highest. The databases of the default heuristics are made at the first use (`Once`), because they take too long to be made when the package is precompiled. They are also used by the benchmarks.
      + `src/pattern_database.jl` — `PatternDatabase` and `permutationindex`, to make heuristics. Large tables don't fit in the cache: read the costs of all the neighbours together, before the branches.
      + `src/a_star.jl` — core algorithm and `AStarResult` struct.
      + `src/ida_star.jl` — `idastar`, IDA* with a bounded table of visited states. It returns an `AStarResult` and reuses `WidenCost`.
      + `src/parallel_a_star.jl` — `parallel_astar` (HDA\*). Each worker only touches its own states, and exchanges the others through the mailboxes: the order of the atomic operations in `_send!` and `_wait!` is what makes the end of the search correct, and the received states must wait until their cost is needed (see `_receive!`), otherwise slow heuristics make it much slower.
      + `src/parallel_ida_star.jl` — `parallel_idastar`, that runs the same `_idastar_iteration!` in more tasks. In `idastar` the `worker` is `nothing`, so the compiler removes the code that shares the states: keep it so. Its tests call `yield()` in the functions of the problem, so that the tasks also alternate with only one thread.
      + `src/disk_a_star.jl` — `disk_astar`. Everything that grows with the search is in files that are only read and written in long sequences, and the states are split in buckets by hash: how it works is explained at the top of the file. Its tests lower the memory to split the buckets many times.
      + `src/anytime_a_star.jl` — `anytime_astar`, based on ARA*: rounds of weighted A* with lower and lower weights. A node that was expanded is never changed, a cheaper path to it creates a new one, so that the cost of each node is always the one of its path.
      + `src/bidirectional_a_star.jl` — `bidirectional_astar`. The order of the states and when the search can end are explained at the top of the file: they depend on each other, so don't change only one of them.
      + `lib/AStarSearchPuzzles/src/alignment.jl` — sequence alignment, with tables of the exact costs of three sequences as the heuristic. It is also used by the benchmarks.
      + `lib/AStarSearchPuzzles` — a separate package with all the examples, that has its own tests. `src/puzzle.jl` has the interface: each puzzle has its own type and module, and `solve(puzzle, algorithm; kwargs...)` passes everything to the algorithm. If some moves can't be undone it needs `predecessors(puzzle, state)`, that is only passed to `bidirectional_astar`. Each puzzle also needs `showstate(io, puzzle, state)`, that is how the puzzle itself is displayed too. Never define `solve` for the states, that are often plain numbers: it would be type piracy. The docs pages explain the ideas in words and link to the source: their code snippets only show how to use and tune the puzzle, never its implementation. The only problem with its full code is the knight of the quick start, in the README and in the docs home page.
      + `lib/AStarSearchPuzzles/src/sokoban.jl` — Sokoban, with a heuristic that returns `Inf` for the dead ends.
      + `lib/AStarSearchPuzzles/src/rover.jl` and `examples/smoothing.jl` — a path on a grid, then its smoothing with Metaheuristics.jl. `examples/` has the scripts that need other packages, that aren't tested: run them by hand after a change, `smoothing.jl` also makes the images of its docs page.
      + `lib/AStarSearchPuzzles/src/planning.jl` — a small planner with the LM-cut heuristic.
  - Editing guidance for PRs produced by AI agents:
    
      + Run `Pkg.test()` locally and make sure `Aqua` checks still pass.
      + Keep changes minimal and focused: editing the core algorithm requires adding clear benchmarks or test updates (see `benchmark/`).
      + Preserve public API and exports in `src/AStarSearch.jl`.

If anything here is unclear or you want more examples (benchmarks, code snippets from the tests), tell me which area to expand and I will iterate.
