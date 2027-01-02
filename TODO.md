# AStarSearch.jl Development Goals

## DataStructures.jl

  - [x] Remove the dependency
    
      + The heap of `astar` and `anytime_astar` is in `src/heap.jl`: a plain copy of the one of DataStructures.jl is as fast, while reusing the root left empty by the last removal is about 5-10% faster on the 15 puzzle and 20-30% on Collatz
      + Tried and slower: comparisons without branches, 4 children for each entry, moving the last entry down to a leaf and then up
      + Buckets of states with the same cost only work with small integer costs, and aren't much faster than the new heap
      + The uninformed searches use a `Vector` both as a stack and as a queue, the searches are as fast as with `Stack` and `Deque`

## Memory

  - [x] Compact index of the known states
    
      + Result: a table with 8 bytes for each slot in `src/state_index.jl`, instead of a `Dict` that also contains the states. `astar`, `parallel_astar` and `memory_bounded_astar` use it when the states have a fixed size and there is no custom `key`
      + The states are compared with the ones of the nodes, so different states with the same hash are never confused
      + Computing many hashes before using them, and skipping the empty slots, makes the growth of the table several times faster. Without this it was slower than the `Dict`
      + Next: the same in `anytime_astar` and `bidirectional_astar`

  - [x] A search that uses the disk, with a limit on the memory
    
      + Result: `disk_astar`, where the known states, the open ones and the paths are in files, for searches of hours or days. It is separate from `astar`, because the states can't be expanded in the same order
      + Tried and dropped: `astar` with only its nodes in a file. The open set and the index still filled the memory, and reading single states at random is slow
      + The open states are the largest part: without separating them by estimated total cost and removing the repeated ones, the alignment of 8 proteins wrote 190 GB in 3 minutes for a tenth of the search
      + Inside a group the states have to be expanded from the lowest estimated total cost. Starting from the last one found, a dense graph of 2,000 states never ended
      + Next: continue a search that was interrupted, since everything is already in the files

## Performance comparisons

  - [x] Dense graph benchmark
    
      + Add a complete graph with random weights to the suite, for example with 300, 1000 and 3000 nodes: almost every expansion finds cheaper paths to open states, the opposite of the 15 puzzle
      + Measure it before and after the lazy deletion change: with 3000 nodes, from 0.23 s to 0.06 s with random weights and from 15.5 s to 0.34 s in the worst case
      + Check the size of the open heap, since outdated entries are now kept until they are popped

  - [x] Comparison with Node
    
      + Use [a-star](https://www.npmjs.com/package/a-star), whose options, statuses and partial path on timeout are nearly the same as ours, on Collatz and the 15 puzzle
      + It reorders the whole open set when it finds a cheaper path, like `astar` did up to 0.8.0, so also compare with a maintained package such as [ngraph.path](https://www.npmjs.com/package/ngraph.path) on explicit graphs

  - [x] Comparison with Python
    
      + Extend `benchmark/python`, that only runs Collatz with [astar](https://pypi.org/project/astar/), to the 15 puzzle and the dense graph
      + Add `networkx` on the dense graph, as a reference for explicit graphs

  - [x] Make the comparisons fair and repeatable
    
      + Same boards, heuristic and state representation in every language, read from a shared file
      + Check that the costs are the same, and report expanded states per second and peak memory next to the time, because ties are broken differently
      + One script to run everything and write a table for the docs

## More algorithms

Memory is now the limit on hard 15 puzzles (up to 2.4 GB in 10 s), so the first ones are those that use less of it.

  - [x] IDA\*: depth first search with an increasing limit on the estimated total cost
    
      + Memory only grows with the length of the path, and it can reuse most of the interface of `astar`
      + Weak when many paths lead to the same state (grids) or when the costs are all different: there is a bounded table of visited states, that helps but isn't enough on large grids
      + Result: it solves the hardest of ten 1000-move shuffles with 0.3 GB instead of 4 GB, but in 81 s instead of 20 s. With a 10 s timeout `astar` still solves more boards (7 of 10 against 3)
      + These results are with the simple heuristic. With linear conflict (see below) the same board takes 1 s with `astar` and 3.5 s with `idastar`
      + Next: pattern databases (see below) would reduce the repeated visits even more

  - [x] Weighted and anytime search
    
      + Weighted A\*: a `weight` parameter instead of multiplying the heuristic by hand
      + Anytime A\*: `anytime_astar`, based on ARA\*. On ten 1000-move shuffles it finds a solution within 10 ms, 9 to 13% more expensive than the best on average, and it needs about the same time as `astar` to be sure of the best one
      + Tried without gains: checking the goal when a state is generated instead of when it is expanded

  - [ ] More control on the anytime search
    
      + A function called each time a better path is found. The limit on the expanded states is in [Control on the search](#control-on-the-search)
      + On the Tower of Hanoi it expands 2 to 3 times the states of `astar`: try different ways to lower the weight

  - [ ] Beam search: keep only the best states at each depth, with bounded memory but no guarantees

  - [x] Bidirectional search
    
      + Result: `bidirectional_astar`, with an optional `predecessors` function. Without a heuristic it expands 6 to 1000 times fewer states than `astar` on the 15 puzzle, the pancakes and the Tower of Hanoi, while with linear conflict it is about 3 times slower on hard 15 puzzles
      + Choosing the side with fewer generated states is about as good as the one with fewer open states, and it can't ignore one of the sides forever. Choosing the lowest priority is much worse when the heuristic only works for one goal
      + Next: with an inconsistent heuristic or a `weight` it ends when one of the two searches would end by itself. [NBS](https://arxiv.org/abs/1703.03868) has a better bound for that case

  - [x] Memory bounded A\*
    
      + Result: `memory_bounded_astar`, based on [A\*+IDA\*](https://doi.org/10.24963/ijcai.2019/168). On the hardest of ten 1000-move shuffles, with the simple heuristic, it takes 17 s and 0.5 GB, against 23 s and 3.5 GB of `astar` and 71 s and 0.3 GB of `idastar`
      + [A\*+BFHS](https://arxiv.org/abs/2103.12701), that switches to a search that keeps only a few layers, wasn't chosen because it needs moves that cost 1, and with moves that can't be undone it can't recognize all the repeated states
      + Still weak when many paths lead to the same state, such as grids and the Tower of Hanoi, if the limit is much lower than the states needed by `astar`
      + Next: `idastar` could also raise its limit further when an iteration is too short. With costs that are all different this makes `memory_bounded_astar` up to 10 times faster

  - [x] Better heuristics
    
      + Done: linear conflict for the 15 puzzle, in the example and in the benchmarks. With a 10 s timeout both `astar` and `idastar` solve ten 1000-move shuffles out of ten
      + Done: `PatternDatabase`, a reusable way to build pattern databases with a search from the goal, used by the 24 puzzle, the Rubik's Cube and the torus
      + Reading the costs of all the neighbours together makes it 3 times faster on tables that don't fit in the cache. Next: fill a table with more threads, and save it to a file
      + On the 24 puzzle, also considering where the empty cell can go raises the average estimate from 77.7 to 80.6 moves, more than groups of 6 tiles instead of 5 (78.7)

  - [ ] Neural network heuristic, trained on the results of `astar`
    
      + Idea: encode in the heuristic what `astar` learns by searching. Solve many boards and train a network to predict the remaining cost from a state
      + Each solved board gives many examples: with an optimistic and consistent heuristic, the remaining cost is exact for every state in the path. Start with the 15 puzzle, with boards from easy to hard
      + A network can overestimate, so the best path is no longer guaranteed: measure how often and by how much the cost is higher. Training can penalize overestimates, see [Learning Admissible Heuristics for A\*](https://arxiv.org/abs/2509.22626)
      + It has to win on time, not only on expanded states: a network is much slower to evaluate than linear conflict. Try a small one first, then evaluating many states together, which `astar` can't do now since it calls `heuristic` on one state at a time
      + Success: on boards not used for training, less total time than linear conflict, or boards that it can't solve before the timeout
      + Keep it as an example with its own project, so that the package doesn't depend on a machine learning library

## Control on the search

  - [ ] Limit on the expanded states
    
      + Stop after a given number of states, for `astar` and the other searches: unlike the `timeout` it is repeatable, so the result doesn't depend on the machine
      + Decide the name of the argument, and the status of a search that was stopped by it

  - [ ] Resume a stopped search
    
      + After a `timeout`, or the limit on the expanded states, go on from where the search stopped instead of starting again
      + The result has to be the same as the one of a single longer search
      + Decide which searches can support it

  - [ ] Export the state of a search
    
      + Optional, maybe as a field of the result: by default the open and closed states shouldn't be kept in memory after the search
      + It could be what is needed to resume a search, so design the two together. It is also useful to inspect or draw what was explored

  - [ ] Actions in the result
    
      + Return the moves of the path next to its states, for example the name of the action in the planning example, that now has to look for it again from each pair of states
      + It can already be done with the action inside the state and a `key` that ignores it, but then the compact index of the known states isn't used
      + It should stay optional, without a cost for the searches that don't need it

## Parallel and distributed search

`astar` uses a single thread. An overview of the possible approaches is in [A Survey of Parallel A\*](https://arxiv.org/abs/1708.05296).

  - [x] Decide the requirements first
    
      + `neighbours`, `heuristic`, `cost` and `key` have to be thread safe: document it, and keep the parallel versions as separate functions
      + The first path found is not always the best: the search has to go on until no open state, or message in transit, can improve it
      + Measure speedup from 1 to N threads against the sequential `astar`, both with a cheap heuristic (15 puzzle) and with an expensive one

  - [ ] Simple baselines with threads
    
      + Independent searches in parallel, for many starts or for different weights, taking the first or the best result: little code, useful on its own
      + `astar` with a single open set shared by all the threads: easy, but the lock is expected to cancel the gain when expanding a state is cheap

  - [x] Hash distributed A\* ([HDA\*](https://arxiv.org/abs/1201.3204)) with threads
    
      + Result: `parallel_astar`. With 4 threads on 4 cores it is about 2 times faster than `astar` on hard 15 puzzles, and 2.8 times if the heuristic takes 5 microseconds. No gain under a few tens of milliseconds
      + 4 independent `astar` at the same time are already 1.2 times slower than one alone, because they share the memory: the limit on that machine is a bit more than 3 times
      + The states in excess, 10 to 40% on the 15 puzzle, are nearly all of the threads that go ahead while the others are still working on lower costs
      + Putting aside the received states until their cost is needed is essential when the heuristic is slow: without it a search was 2 times slower than `astar` instead of 2 times faster
      + Tried without gains with 4 threads: sending the states one by one, or in groups of more than 32. Loading in advance the part of the dictionary needed by the next states makes a single thread 20% faster, but it needs the internals of `Dict`
      + Next: `anytime_astar` with threads, and choosing the thread from a part of the state instead of its hash, to send fewer messages

  - [x] Parallel IDA\*
    
      + Result: `parallel_idastar`, a separate function because the functions of the problem have to be thread safe. Busy threads give the states closest to the start to the idle ones, instead of splitting the first levels in advance, because the subtrees have very different sizes. About 3 times faster with 4 cores on hard 15 puzzles
      + In a whole iteration, 4 threads expand 3 to 12% more states than one on the 15 puzzle, because each has its own table of visited states. It is about 27% on the pancakes, and 3 to 4 times the states on grids and on the Tower of Hanoi, where there is no gain
      + Next: a table shared by all the threads for those problems, and threads in the second phase of `memory_bounded_astar`

  - [ ] More processes or machines
    
      + Port HDA\* to the `Distributed` standard library, to also use the memory of more machines. `key` must return the same value in every process
      + Keep it in a package extension or a separate package, so that the main one stays light
      + The Redis experiment in the `feature/distributed_search` branch is a greedy search with one shared queue, that stops at the first goal and doesn't track costs: compare it with HDA\* before going on, since every state goes through the network and the queue

## Puzzles package

  - [x] `AStarSearchPuzzles` in `lib/`, with all the examples. The parts that need Makie or Metaheuristics.jl stay in `examples/`, or their dependencies would be installed for everybody
  - [x] Display the states, that are often packed in a number: `showstate(puzzle, state)`
  - [ ] Register it, with a second [TagBot step](https://github.com/JuliaRegistries/TagBot#subpackage-configuration) for its subfolder

## More puzzles and examples

Each one should come with an example, tests and a documentation page, like the maze and the torus.

  - [x] 24 puzzle: the 5x5 version of the 15 puzzle, with pattern databases that can be added
  - [x] Rubik's Cube: the highest of three pattern databases, that work for any goal
  - [x] Pancake problem: sort a stack by flipping its top part, with the simple but strong gap heuristic
  - [ ] Rush Hour: sliding cars on a grid, where good heuristics are less obvious
  - [x] Sokoban: detecting deadlocks (boxes that can't be moved to a goal anymore) matters as much as the heuristic. A box that closes the way to the other goals is still not detected
  - [x] Four-peg Tower of Hanoi: many paths lead to the same state, a hard case for IDA\* and a good one for bidirectional search
  - [x] A problem with different costs: the alignment of up to 8 proteins. With 8 globins and a gap penalty of 3, `parallel_astar` with an `upperbound` needs 4 GB. The harder test for `disk_astar` is the alignment of 10 proteins, that doesn't fit in 14 GB
  - [x] Path smoothing: the path of a rover on a grid is the start of an optimizer, that moves its points in a continuous space
  - [x] Parking a car: continuous positions in bins, as in Hybrid A\*. Still missing from that algorithm: a heuristic that knows the obstacles, and a direct curve to the goal
  - [x] Planning: states described by facts and actions, with the LM-cut heuristic computed from the actions. The tests have blocks world, logistics and gripper
