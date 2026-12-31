# Choosing an Algorithm

Start with [`astar`](@ref), and try the others if it is too slow or it needs too much memory. The [table in the home page](@ref "Which Algorithm to Use") is a summary of this page.

## Changing the Algorithm

All the search functions can be called with the same arguments, so it is easy to try them on the same problem:

```julia
searches = (
  astar, parallel_astar, idastar, parallel_idastar,
  memory_bounded_astar, anytime_astar, bidirectional_astar, breadthfirst,
)
for search in searches
  result = search(neighbours, start, goal; heuristic = h, timeout = 10)
  println(search, ": ", result.status, ", ", length(result.path) - 1, " moves")
end
```

The arguments that don't make sense for an algorithm are ignored, such as `heuristic` in `breadthfirst`, while a name that the function doesn't know is an error. These are the exceptions, and the arguments that only some functions have:

| Function                                                                    | Its own arguments        | Differences from `astar`                                                                                           |
|:----------------------------------------------------------------------------|:-------------------------|:-------------------------------------------------------------------------------------------------------------------|
| [`parallel_astar`](@ref)                                                    | `ntasks`                 | The functions of the problem have to be [thread safe](@ref "Thread Safety")                                        |
| [`idastar`](@ref)                                                           | `tablesize`              | `reopen_closedset` has no effect, because it isn't needed                                                          |
| [`parallel_idastar`](@ref)                                                  | `tablesize`, `ntasks`    | Like `idastar`, and the functions have to be [thread safe](@ref "Thread Safety")                                   |
| [`memory_bounded_astar`](@ref)                                              | `maxstates`, `tablesize` |                                                                                                                    |
| [`disk_astar`](@ref)                                                        | `folder`, `maxmemory`, `ntasks`| The states need a [fixed size](@ref "Choosing the State"), and the functions have to be [thread safe](@ref "Thread Safety"). `folder` is required, `reopen_closedset` has no effect|
| [`anytime_astar`](@ref)                                                     |                          | `weight` is the one of the first search, by default 3. The result also has a `bound`                               |
| [`bidirectional_astar`](@ref)                                               | `predecessors`           | `goal` has to be a state, and `isgoal` can only be `==`. It needs the `predecessors` if some moves can't be undone |
| [`breadthfirst`](@ref), [`iterative_deepening`](@ref), [`depthfirst`](@ref) | `maxdepth`               | They ignore `heuristic`, `reopen_closedset` and `weight`. `cost` is only used for `maxcost`, `upperbound` and to measure the path found |

## A*

[`astar`](@ref) finds the best path, and explores each state at most once if the heuristic is consistent. It has to store all the states that it finds, so on hard problems the memory can run out before your patience: a hard 15 puzzle can need some gigabytes.

  - **Good fit**: almost everything, until it takes too much time or memory
  - **Bad fit**: problems with a weak heuristic and a known goal, where [`bidirectional_astar`](@ref) can be much faster

## Weighted A*

With a `weight` greater than 1, `astar` follows the heuristic more closely. It is usually much faster, and the cost of the path is at most `weight` times the best one, if the heuristic is optimistic and consistent:

```julia
# the cost is at most twice the best one
result = astar(neighbours, start, goal; heuristic = h, weight = 2)
```

In practice the path is often much better than the limit. In the [Pancake example](examples/pancake.md), a `weight` of 2 makes the search 1000 times faster and the paths only cost 1.7% more. The other variants of A* accept the `weight` too.

Don't use it together with `reopen_closedset = true`: the search could become much slower.

## Anytime A*

When its time is over `astar` only returns a partial path. [`anytime_astar`](@ref) starts from a high `weight` to quickly find a path to the goal, then it improves it with lower and lower weights, until it is the best one or the `timeout` is over. The `bound` of the result says how far from the best cost it can be:

```julia
result = anytime_astar(neighbours, start, goal; heuristic = h, timeout = 1)
result.status == :success # as soon as a path was found
result.cost               # at most result.bound times the best cost
```

For example, on ten 15 puzzles shuffled with 1000 random moves:

| Timeout | Solved by `astar` | Solved by `anytime_astar` | Cost of `anytime_astar`, compared to the best |
|:------- |:----------------- |:------------------------- |:--------------------------------------------- |
| 0.01 s  | 0 of 10           | 10 of 10                  | 1.13                                          |
| 0.1 s   | 1 of 10           | 10 of 10                  | 1.06                                          |
| 1 s     | 7 of 10           | 10 of 10                  | 1.00                                          |

  - **Good fit**: problems with a limited time, where it is easy to find a path but hard to find the best one. See the [Pancake example](examples/pancake.md)
  - **Less memory**: once it has found a path it doesn't store the states that can't improve it. When there are many neighbours and the heuristic is strong, starting from a `weight` just over 1 can save most of the memory: see the [Sequence Alignment example](examples/alignment.md)
  - **Bad fit**: problems without paths much easier to find than the best one, such as the [Tower of Hanoi](examples/hanoi.md), or with a heuristic that is often more than the real cost, because then `bound` is not valid

Without a `timeout` it finds paths with the same cost as `astar`. In our examples it took from a third less time than `astar` to three times more.

## Parallel A*

[`parallel_astar`](@ref) splits the states among more threads: each one has its own open and closed sets. Start Julia with `julia --threads=auto`, or with the number of threads to use:

```julia
result = parallel_astar(neighbours, start, goal; heuristic = h)
```

  - **Good fit**: searches that take at least some tenths of a second, above all if `neighbours`, `heuristic` or `cost` are slow. With 4 threads on 4 cores it is about 2 times faster than `astar` on hard 15 puzzles, where expanding a state takes less than a microsecond, and 2.8 times faster if the heuristic takes 5 microseconds. Unlike `parallel_idastar`, it also works when many paths lead to the same states
  - **Bad fit**: searches that take less than a few tens of milliseconds, or that don't fit in memory: it needs more than `astar`. A `weight` greater than 1 can already make the search so short that more threads don't help

The functions of the problem have to be [thread safe](@ref "Thread Safety").

The threads don't always expand the best state of the whole search, but the best one of their own. So they can also visit states that `astar` wouldn't reach, with a much higher estimated total cost: the functions have to work for them too, for example without overflowing. If there are infinite states and some of them can't be handled, set `maxcost`.

The cost of the path is the same each time, if the heuristic is optimistic. The path itself and the number of expanded states can change.

## Bidirectional A*

[`bidirectional_astar`](@ref) runs a search from the start and one from the goal, until they meet and no better path can exist. Each one only has to cover about half of the distance, and since the number of states usually grows very quickly with the distance, two short searches can be much cheaper than a long one. For example, with a timeout of 3 and 10 seconds for each puzzle:

| 15 puzzles                                       | `astar`           | `bidirectional_astar` |
|:------------------------------------------------ |:----------------- |:--------------------- |
| Shuffled with 50 random moves, no heuristic      | 7 of 10 in 12 s   | 10 of 10 in 0.1 s     |
| Shuffled with 1000 random moves, linear conflict | 10 of 10 in 10 s  | 10 of 10 in 33 s      |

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

  - If the `key` merges equivalent states, like in [Custom Keys](@ref), the search restarts the first time that it happens, because then it can only use the estimates towards the goal. The path is still the best one, as long as the moves that arrive in the merged states are equivalent too, like the ones that leave from them. It is always true for a symmetry, but maybe not for a `key` that ignores a field
  - It estimates the cost from the start with `heuristic(start, state)`, so the heuristic should work for any goal, like the Manhattan distance. If it only works for one goal the path is still the best one, but the second search can only use the estimates towards that goal

The first path found isn't always the best one, so the search goes on until no better path can exist. The states are ordered as in BAE\* and DIBBS (see the [References](references.md)), so that with a consistent heuristic a state is never expanded twice by the same side.

## Memory-Bounded A*

[`memory_bounded_astar`](@ref) runs `astar` until it has stored `maxstates` states, then it continues from the open ones with a depth first search like the one of `idastar`, that doesn't store any more:

```julia
# 1 to 2 GB if a state is a single number
result = memory_bounded_astar(neighbours, start, goal; heuristic = h, maxstates = 10^7)
```

Compared with the other two on a hard 15 puzzle that needs 56 moves, with a simple heuristic (a [stronger one](examples/15puzzle.md) makes all of them much faster):

|                        | Time | Peak memory of the process |
|:---------------------- |:---- |:-------------------------- |
| `astar`                | 23 s | 3.5 GB                     |
| `memory_bounded_astar` | 17 s | 0.5 GB                     |
| `idastar`              | 71 s | 0.3 GB                     |

  - **Good fit**: puzzles with a strong heuristic, that are too hard to keep all the states in memory. The costs can also be all different. See the [15-Puzzle example](examples/15puzzle.md)
  - **Bad fit**: large grids, mazes and other problems where many paths lead to the same states, if the limit is reached long before the end of the search. On a 200x200 grid with random costs `astar` needs 0.1 seconds, while with room for half of the states it doesn't finish in 6 seconds

Set `maxstates` as high as the memory allows: if the limit isn't reached, it is the same as `astar`. The default is a million, that needs 100 to 200 MB if a state is a single number. On puzzles where generating a state is very fast a low limit can be even faster than `astar`, because storing a state takes longer than visiting it again.

## A* on the Disk

[`disk_astar`](@ref) keeps everything that grows with the search in files: the known states, the open ones and the paths. So it can run for hours or days with a limit on the memory, and it uses all the threads of Julia:

```julia
result = disk_astar(neighbours, start, goal; heuristic = h, folder = "/data", maxmemory = 4 * 10^9)
```

The states are split in groups by their hash, and each thread has only one group in memory. The new states are written in the files of their groups, and whether they are already known is only checked when their group is read again. The states aren't expanded in the same order as `astar`, but in rounds with an increasing limit on the estimated total cost.

For example, on the alignment of proteins with a gap penalty of 3, with 4 threads, states of 128 bits and the cost of a quick weighted search as `upperbound`:

| Time and peak memory of the process | `parallel_astar`    | `disk_astar`    | `maxmemory` |
|:----------------------------------- |:------------------- |:--------------- |:----------- |
| 8 proteins                          | 2 min, 2.1 GB       | 3 min, 0.9 GB   | 500 MB      |
| 9 proteins                          | 14 min, 7.5 GB      | 21 min, 1.1 GB  | 500 MB      |
| 10 proteins                         | more than 14 GB     | 87 min, 2.6 GB  | 2 GB        |

The memory of `disk_astar` doesn't grow with the search: with 10 proteins it was the same from the first quarter of an hour to the end. About 0.6 GB of it are of Julia and the tables of the heuristic. The files took up to 23 GB, but in total it wrote 290 GB, because each path to a state is written before knowing if it is useful.

  - **Good fit**: long searches where many paths lead to the same states, or where `neighbours`, `heuristic` and `cost` take most of the time. See the [sequence alignment example](examples/alignment.md)
  - **Bad fit**: searches that fit in memory, where `parallel_astar` is faster, and puzzles where generating a state is very fast and `memory_bounded_astar` or `parallel_idastar` are enough. It is also slow when only a few states can be expanded at the same time, such as in a long corridor: the group of each one has to be read from the disk

The states need a fixed size (see [Choosing the State](@ref)), and the functions of the problem have to be [thread safe](@ref "Thread Safety"). A solid state drive is recommended. The files aren't a way to save the search: they are deleted at the end, and if Julia is closed the search has to start again.

`maxmemory` doesn't include Julia itself and the data of your functions, such as the tables of the heuristic. The operating system also keeps a part of the files in the free memory to read them faster, but it releases it when something else needs it.

## IDA*

[`idastar`](@ref) finds paths with the same cost as `astar` with a nearly constant amount of memory, by repeating a depth first search with an increasing limit on the estimated total cost. The price is visiting the same states many times:

  - **Good fit**: puzzles where every move costs the same and the heuristic is strong. See the [15-Puzzle example](examples/15puzzle.md)
  - **Bad fit**: large grids and mazes, where many paths lead to the same states, and problems where the costs are almost all different, because every limit adds just a few states. On a 100x100 maze with random costs `astar` needs 2 ms, while `idastar` doesn't finish in 3 seconds

It remembers a limited number of visited states (`tablesize`) to reduce the repeated work.

## Parallel IDA*

[`parallel_idastar`](@ref) splits each iteration of `idastar` among more threads. Start Julia with `julia --threads=auto`, or with the number of threads to use:

```julia
result = parallel_idastar(neighbours, start, goal; heuristic = h)
```

  - **Good fit**: the same problems as `idastar`, if they take at least some milliseconds. With 4 threads on 4 cores it is about 3 times faster on hard 15 puzzles, and slightly faster than `parallel_astar` with much less memory. See the [15-Puzzle example](examples/15puzzle.md)
  - **Bad fit**: problems where many paths lead to the same states, even if the ones remembered by `idastar` are enough to avoid most of the repeated visits. Each thread only remembers the states that it visited itself: on a 60x60 grid without obstacles 4 threads expand almost 4 times the states of one, and take longer

The functions of the problem have to be [thread safe](@ref "Thread Safety").

The cost of the path is the same each time, if the heuristic is optimistic. The path itself and the number of expanded states can change, because they depend on which thread finds a goal first.

## Uninformed Searches

They don't use the costs and the heuristic to choose the path, and have a `maxdepth` argument to limit the number of steps of the path. The `cost` of the result is the total one of the path that they found, computed with your `cost` function: by default it is the number of steps, while with costs that aren't all the same a cheaper path could exist. With a `maxcost` or an `upperbound` they only find paths within the limit, but they might explore a state more than once.

  - [`breadthfirst`](@ref) explores all the states at the same depth before going further, so the path has the fewest steps. It has to store all the states that it finds
  - [`iterative_deepening`](@ref) repeats a depth first search with a higher and higher `maxdepth`. The path also has the fewest steps, but it visits the states near the start many times. With `enable_closedset = false` it needs very little memory, but if the goal can't be reached and the state space has loops it never ends
  - [`depthfirst`](@ref) follows a path as far as it can before trying another one. It returns the first path that it finds, that can be very long. In an infinite state space it might never end, unless there is a `maxdepth`

## Thread Safety

[`parallel_astar`](@ref), [`disk_astar`](@ref) and [`parallel_idastar`](@ref) call the functions of the problem from more threads at the same time, so they have to be thread safe, and so do `==` and `hash` if your states define them. They are if they only read their arguments and constant data, like most of them. They aren't if they change something that they share:

```julia
const known = Dict{State, Int}()
# wrong: more threads change the dictionary at the same time
heuristic(state, goal) = get!(() -> slowheuristic(state, goal), known, state)

const buffer = State[]
# wrong: the array is overwritten while another thread is reading it
neighbours(state) = append!(empty!(buffer), moves(state))
```
