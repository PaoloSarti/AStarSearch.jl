# References

These are the papers behind each search function, and where our implementation is different from them.

## A\*

Used by [`astar`](@ref).

  - Hart, P. E., Nilsson, N. J. and Raphael, B. (1968). [A Formal Basis for the Heuristic Determination of Minimum Cost Paths](https://doi.org/10.1109/TSSC.1968.300136). IEEE Transactions on Systems Science and Cybernetics 4(2), 100-107
  - Dijkstra, E. W. (1959). [A note on two problems in connexion with graphs](https://doi.org/10.1007/BF01386390). Numerische Mathematik 1, 269-271

The original algorithm visits again a closed state when it finds a cheaper path to it, and the paper proves that it never happens if the heuristic is consistent. `astar` relies on that by default, and `reopen_closedset = true` gives the original behaviour. Without a heuristic it is the same as Dijkstra's algorithm, that stops when it reaches the goal.

## Weighted A\*

Used by the `weight` of [`astar`](@ref), [`parallel_astar`](@ref), [`disk_astar`](@ref), [`idastar`](@ref), [`parallel_idastar`](@ref) and [`bidirectional_astar`](@ref).

  - Pohl, I. (1970). [Heuristic search viewed as path finding in a graph](https://doi.org/10.1016/0004-3702%2870%2990007-X). Artificial Intelligence 1(3-4), 193-204
  - Likhachev, M., Gordon, G. and Thrun, S. (2003). [ARA\*: Anytime A\* with Provable Bounds on Sub-Optimality](https://proceedings.neurips.cc/paper/2003/hash/ee8fe9093fbbb687bef15a38facc44d2-Abstract.html). Advances in Neural Information Processing Systems 16, 767-774

Pohl orders the states by `(1 - w) * g + w * h`. `g + weight * h` gives the same order, with `weight = w / (1 - w)`. That paper has no limit on the cost of the path: that it is at most `weight` times the best one, even if each state is expanded only once, is in the ARA\* paper.

## Parallel A\*

Used by [`parallel_astar`](@ref).

  - Kishimoto, A., Fukunaga, A. and Botea, A. (2013). [Evaluation of a simple, scalable, parallel best-first search strategy](https://doi.org/10.1016/j.artint.2012.10.007). Artificial Intelligence 195, 222-248
  - Burns, E., Lemons, S., Ruml, W. and Zhou, R. (2010). [Best-First Heuristic Search for Multicore Machines](https://doi.org/10.1613/jair.3094). Journal of Artificial Intelligence Research 39, 689-743

It is the HDA\* of Kishimoto et al.: the hash of a state chooses the thread that owns it, the states are sent in groups without waiting for an answer, and a closed state is expanded again when a cheaper path to it arrives. Burns et al. compare it with other ways to use more threads on one machine. There are some differences:

  - The paper sends messages between processes, also on more machines. Here the threads exchange the groups of states in memory, so knowing that no message is still travelling, to end the search, only needs a shared count of the active threads
  - A thread that receives states generated from others with a higher estimated total cost than its own puts them aside until it gets there. The paper adds them all to the open set immediately, that makes the threads that are behind even slower when the heuristic takes time
  - With a `weight` greater than 1 a closed state is expanded again only if it's needed for the path to cost at most `weight` times the best one

## A\* on the Disk

Used by [`disk_astar`](@ref).

  - Hatem, M., Burns, E. and Ruml, W. (2018). [Solving Large Problems with Heuristic Search: General-Purpose Parallel External-Memory Search](https://doi.org/10.1613/jair.1.11209). Journal of Artificial Intelligence Research 62, 233-268

As in PEDAL, the search of the paper, the hash of a state chooses its file, the repeated states are only recognized when their file is read again (delayed duplicate detection), and the open states are separated by their estimated total cost, so that the ones over the current limit aren't read. There are some differences:

  - The number of files isn't chosen at the start: a group of states that doesn't fit in memory is split in two
  - The limit on the estimated total cost is chosen from a sample of the open states, so that each round adds at least a fifth of the states expanded before. It can be raised while some threads are still working, if this adds few states
  - The neighbours that belong to the group in memory are expanded in the same round, without writing them
  - Paths to the same open state are also removed from the files that aren't needed yet, when they have doubled in size

## IDA\*

Used by [`idastar`](@ref).

  - Korf, R. E. (1985). [Depth-first iterative-deepening: An optimal admissible tree search](https://doi.org/10.1016/0004-3702%2885%2990084-0). Artificial Intelligence 27(1), 97-109
  - Reinefeld, A. and Marsland, T. A. (1994). [Enhanced Iterative-Deepening Search](https://doi.org/10.1109/34.297950). IEEE Transactions on Pattern Analysis and Machine Intelligence 16(7), 701-710

The limits on the estimated total cost are the ones of Korf. The table of visited states is a simpler version of the transposition table of Reinefeld and Marsland: it only avoids repeated visits in the same iteration, while theirs also keeps better estimates for the next ones, and a new state always takes the place of the old one.

## Parallel IDA\*

Used by [`parallel_idastar`](@ref).

  - Rao, V. N., Kumar, V. and Ramesh, K. (1987). [A Parallel Implementation of Iterative-Deepening-A\*](https://cdn.aaai.org/AAAI/1987/AAAI87-032.pdf). Proceedings of the 6th National Conference on Artificial Intelligence, 178-182
  - Rao, V. N. and Kumar, V. (1987). [Parallel depth first search. Part I. Implementation](https://doi.org/10.1007/BF01389000). International Journal of Parallel Programming 16(6), 479-499

As in the first paper, each thread has its own stack, the idle ones receive the states closest to the start from the others, and every iteration ends before the limit is raised. There are two differences. In the paper an idle processor looks for work in the stacks of the others, while here the busy threads notice that some are idle and give them one state at a time, so that a stack is only used by its own thread. Each thread also has the same table of visited states as `idastar`.

## Memory-bounded A\*

Used by [`memory_bounded_astar`](@ref).

  - Bu, Z. and Korf, R. E. (2019). [A\*+IDA\*: A Simple Hybrid Search Algorithm](https://doi.org/10.24963/ijcai.2019/168). Proceedings of the 28th International Joint Conference on Artificial Intelligence, 1206-1212

The two phases and the order in which the open states are visited are the ones of A\*+IDA\*. There are three differences in the second phase:

  - The states stored by A\* and the ones in a table of a fixed size are used to avoid repeated visits, while the paper only checks them in the first phase
  - The paper raises the limit to the lowest estimated total cost over it. When that adds too few states, because the costs are almost all different, here the limit goes further, and the search ends when no better path can exist
  - The paper only has puzzles where every move costs 1 and can be undone, while here the costs and the moves can be of any kind

## Anytime A\*

Used by [`anytime_astar`](@ref).

  - Likhachev, M., Gordon, G. and Thrun, S. (2003). [ARA\*: Anytime A\* with Provable Bounds on Sub-Optimality](https://proceedings.neurips.cc/paper/2003/hash/ee8fe9093fbbb687bef15a38facc44d2-Abstract.html). Advances in Neural Information Processing Systems 16, 767-774
  - Hansen, E. A. and Zhou, R. (2007). [Anytime Heuristic Search](https://doi.org/10.1613/jair.2096). Journal of Artificial Intelligence Research 28, 267-297

The rounds with lower and lower weights, the states that wait for the next round and the `bound` are the ones of ARA\*. There are two differences: the states that can't improve the best path found are ignored, as in Hansen and Zhou, and each weight is chosen from the `bound` instead of decreasing by a fixed step.

## Bidirectional A\*

Used by [`bidirectional_astar`](@ref).

  - Sadhukhan, S. K. (2013). Bidirectional heuristic search based on error estimate. CSI Journal of Computing 2(1-2), S1:57-S1:64
  - Sewell, E. C. and Jacobson, S. H. (2021). [Dynamically improved bounds bidirectional search](https://doi.org/10.1016/j.artint.2020.103405). Artificial Intelligence 291, 103405
  - Ikeda, T. et al. (1994). [A fast algorithm for finding better routes by AI search techniques](https://doi.org/10.1109/VNIS.1994.396824). Vehicle Navigation and Information Systems Conference, 291-296
  - Kwa, J. B. H. (1989). [BS\*: An admissible bidirectional staged heuristic search algorithm](https://doi.org/10.1016/0004-3702%2889%2990069-6). Artificial Intelligence 38(1), 95-109

With the default options, the order of the states and the condition to end the search are the ones of BAE\* (Sadhukhan) and DIBBS (Sewell and Jacobson), that are the same algorithm. Ikeda et al. had already used the average of the two heuristics to make both searches agree, but with a different condition to end. Not expanding a state already closed by the other side comes from BS\* (Kwa), like ignoring the ones that can't improve the best path found. The next side to expand is the one that generated fewer states, which is our choice. With `reopen_closedset = true` or a `weight` greater than 1 it doesn't follow these papers: each side is a normal A\*, and the search ends when one of them would end by itself.

## Pattern databases

Used by [`PatternDatabase`](@ref).

  - Culberson, J. C. and Schaeffer, J. (1998). [Pattern Databases](https://doi.org/10.1111/0824-7935.00065). Computational Intelligence 14(3), 318-334
  - Korf, R. E. (1997). [Finding Optimal Solutions to Rubik's Cube Using Pattern Databases](https://cdn.aaai.org/AAAI/1997/AAAI97-109.pdf). Proceedings of the 14th National Conference on Artificial Intelligence, 700-705
  - Korf, R. E. and Felner, A. (2002). [Disjoint pattern database heuristics](https://doi.org/10.1016/S0004-3702%2801%2900092-3). Artificial Intelligence 134(1-2), 9-22
  - Felner, A., Korf, R. E. and Hanan, S. (2004). [Additive Pattern Database Heuristics](https://doi.org/10.1613/jair.1480). Journal of Artificial Intelligence Research 22, 279-318

Culberson and Schaeffer introduced them, on the 15 puzzle. Korf took the highest cost of three databases to solve the Rubik's Cube, and Korf and Felner made databases whose costs can be added. The papers fill the tables with a breadth first search, while here it is Dijkstra's algorithm, because the moves can have different costs. The tables of the papers for the sliding tiles don't distinguish the positions of the empty cell, while the ones of our [24 puzzle](examples/24puzzle.md) do, so that the heuristic is consistent.

## Breadth first search

Used by [`breadthfirst`](@ref).

  - Moore, E. F. (1959). The shortest path through a maze. Proceedings of the International Symposium on the Theory of Switching, Part II, 285-292

Moore used it to find the path with the fewest steps.

## Depth first search

Used by [`depthfirst`](@ref).

  - Tarjan, R. (1972). [Depth-First Search and Linear Graph Algorithms](https://doi.org/10.1137/0201010). SIAM Journal on Computing 1(2), 146-160

The idea is older than this paper, that is the classic analysis of it. Tarjan visits a whole graph, while `depthfirst` stops at the goal.

## Iterative deepening

Used by [`iterative_deepening`](@ref).

  - Korf, R. E. (1985). [Depth-first iterative-deepening: An optimal admissible tree search](https://doi.org/10.1016/0004-3702%2885%2990084-0). Artificial Intelligence 27(1), 97-109

Korf doesn't remember the visited states: with `enable_closedset = false` only the current path and the neighbours of its states are in memory. By default the visited states are remembered too, that needs more memory but avoids repeated visits.
