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

## How They Work

All the searches repeat the same step: they take a state that they already found, and call `neighbours` to find the ones that can be reached from it. This is called **expanding** a state. The states that were found but not expanded yet are the **open set**, and the ones already expanded are the **closed set**, that is used to recognize them when another path leads there. What changes is the order in which the open states are expanded, and how much of this is kept in memory.

This is how some of them look for the same path. Each one expands the same number of states in a frame, and the darker ones are expanded later:

![Four searches from a place to another around some walls: breadthfirst explores nearly everything, astar much less](assets/searches.gif)

Three numbers decide the order in A\* and its variants:

  - `g`: the cost of the best path found so far from the start to the state
  - `h`: the estimated cost from the state to the goal, returned by the `heuristic`
  - `f = g + h`: the estimated total cost of a path that goes through the state

If the heuristic is optimistic, no path that continues from a state through its `g` costs less than its `f`. This is how A\* and its variants can be sure that a path is the best one: they stop when the `f` of every open state is at least the cost of the path found.

## A*

[`astar`](@ref) finds the best path, and explores each state at most once if the heuristic is consistent. It has to store all the states that it finds, so on hard problems the memory can run out before your patience: a hard 15 puzzle can need some gigabytes.

**How it works**: it always expands the open state with the lowest `f`. If more of them have the same, it starts from the one with the highest `g`, because a smaller part of its cost is only an estimate. For example, in this graph the cost is written on each move and the best path is S, A, B, G:

```
S --1--> A --2--> B --2--> G
S --------4-----> B
         A --------6-----> G

h: S = 4, A = 3, B = 2, G = 0
```

| Expanded | Open set after the step, with `g + h = f` | What happened                                                          |
|:-------- |:----------------------------------------- |:---------------------------------------------------------------------- |
| S        | A: 1 + 3 = 4, B: 4 + 2 = 6                | Both neighbours are new                                                |
| A        | B: 3 + 2 = 5, G: 7 + 0 = 7                | The path to B through A is cheaper, so it replaces the previous one    |
| B        | G: 5 + 0 = 5                              | The goal was already found with a cost of 7, and now a better path too |
| G        |                                           | The goal is the best open state: the search ends, with a cost of 5     |

The goal is only accepted when it is its turn, not when it is found for the first time: otherwise the result would have been the path that costs 7. Without a heuristic `f` is just `g`, and this is Dijkstra's algorithm, that explores in every direction. The better the heuristic, the fewer states have an `f` up to the cost of the best path, and the others are never expanded.

  - **Good fit**: almost everything, until it takes too much time or memory
  - **Bad fit**: problems with a weak heuristic and a known goal, where [`bidirectional_astar`](@ref) can be much faster

## Weighted A*

With a `weight` greater than 1, `astar` follows the heuristic more closely. It is usually much faster, and the cost of the path is at most `weight` times the best one, if the heuristic is optimistic and consistent:

```julia
# the cost is at most twice the best one
result = astar(neighbours, start, goal; heuristic = h, weight = 2)
```

**How it works**: the states are ordered by `g + weight * h` instead of `g + h`. The estimated part of the cost counts more, so a state closer to the goal comes before one with a slightly lower `f` but still far from it. Until the goal is reached, one of the open states is always on the best path, and its `g + weight * h` is at most `weight` times the cost of that path: this is where the limit comes from. With a `weight` of 1 it is `astar`, and with a very high one it follows almost only the heuristic.

In practice the path is often much better than the limit. In the [Pancake example](examples/pancake.md), a `weight` of 2 makes the search 1000 times faster and the paths only cost 1.7% more. The other variants of A* accept the `weight` too.

Don't use it together with `reopen_closedset = true`: the search could become much slower.

## Anytime A*

When its time is over `astar` only returns a partial path. [`anytime_astar`](@ref) starts from a high `weight` to quickly find a path to the goal, then it improves it with lower and lower weights, until it is the best one or the `timeout` is over. The `bound` of the result says how far from the best cost it can be:

```julia
result = anytime_astar(neighbours, start, goal; heuristic = h, timeout = 1)
result.status == :success # as soon as a path was found
result.cost               # at most result.bound times the best cost
```

**How it works**: it is a sequence of weighted searches, each one continuing from the previous one:

 1. The first search has a `weight` of 3, and ends as soon as it reaches the goal
 2. The `bound` is the cost of the path found divided by the lowest `g + h` among the states that are still to expand, because no better path can cost less than that
 3. The next weight is halfway between 1 and the `bound`. The states still to expand are ordered again with it, and the search goes on until it finds a better path, or it is sure that the one it has is good enough for this weight
 4. Steps 2 and 3 are repeated until no state can lead to a better path

In each search a state is expanded at most once. If a cheaper path to it is found later, it waits for the next search. The states that were already expanded, and whose path didn't change, aren't expanded again, so the whole sequence costs much less than separate searches. Once there is a path, the states with a `g + h` that isn't lower than its cost are ignored.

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

[`parallel_astar`](@ref) splits the states of `astar` among more threads. Start Julia with `julia --threads=auto`, or with the number of threads to use:

```julia
result = parallel_astar(neighbours, start, goal; heuristic = h)
```

**How it works**: the hash of a state decides which thread it belongs to, so the same state always goes to the same one. Each thread has its own open and closed sets, and expands the best state among its own. The neighbours usually belong to other threads, and are sent to them in small groups, without waiting for an answer. The threads share nearly nothing else, so they rarely have to wait for each other.

There are two differences from `astar`. A state can be reached with an expensive path, because the cheaper one is still being explored by another thread: then it is expanded again when the cheaper path arrives. For the same reason the first path to the goal might not be the best one, so the search only ends when no thread has a state that could improve it, and no state is still being sent.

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

**How it works**: each side has its own open and closed sets, and at each step the side that has generated fewer states expands one. When a side finds a state that the other one already knows, the two halves together are a path. The first path found isn't always the best one, so the search goes on until no better path can exist.

To know it soon, the states aren't ordered by `f` but by `f + d`, where `d` is the difference between `g` and the estimated cost between the state and the beginning of its own side. That is how wrong the estimate was on the part already explored. A path not found yet costs at least the average of the lowest `f + d` of the two sides, so when it reaches the cost of the best path found, the search ends. This is the order of BAE\* and DIBBS (see the [References](references.md)), and with a consistent heuristic the same side never expands a state twice.

With a `weight` greater than 1 or `reopen_closedset = true` each side is instead a normal A\*, ordered by `g + weight * h`.

  - **Good fit**: problems without a strong heuristic, such as the [Tower of Hanoi](examples/hanoi.md)
  - **Bad fit**: problems with a strong heuristic, that already avoids most of the states. On hard 15 puzzles with the linear conflict heuristic it is about 3 times slower than `astar`

The second search has some requirements:

  - The goal has to be a state, not a condition checked by `isgoal`
  - If some moves can't be undone, it needs to know from which states a state can be reached. Otherwise it uses the `neighbours` for the second search too, and it can return `:nopath` even if there is a path:

```julia
# n can become n + 1 or 2n
neighbours(n) = [n + 1, 2n]
predecessors(n) = iseven(n) ? [n - 1, n ÷ 2] : [n - 1]

bidirectional_astar(neighbours, 1, 1000; predecessors)
```

  - If the `key` merges equivalent states, like in [Custom Keys](@ref), the search restarts the first time that it happens, because then it can only use the estimates towards the goal. The path is still the best one, as long as the moves that arrive in the merged states are equivalent too, like the ones that leave from them. It is always true for a symmetry, but maybe not for a `key` that ignores a field
  - It estimates the cost from the start with `heuristic(start, state)`, so the heuristic should work for any goal, like the Manhattan distance. If it only works for one goal the path is still the best one, but the second search can only use the estimates towards that goal

## Memory-Bounded A*

[`memory_bounded_astar`](@ref) runs `astar` until it has stored `maxstates` states, then it continues from the open ones with a depth first search like the one of `idastar`, that doesn't store any more:

```julia
# 1 to 2 GB if a state is a single number
result = memory_bounded_astar(neighbours, start, goal; heuristic = h, maxstates = 10^7)
```

**How it works**: the first part is exactly `astar`, and if it finds the goal before the limit there is nothing else. Otherwise the second part works in rounds, each one with a limit on `f`, that starts from the lowest one among the open states:

 1. For each open state with an `f` up to the limit, a depth first search visits everything below it that is within the limit
 2. The open state then gets the lowest `f` found over the limit, that is a better estimate than the one it had. If there is nothing over the limit it is removed
 3. The next round has a higher limit, until the goal is found and no open state can lead to a better path

The states stored by the first part aren't wasted: a visit stops when it arrives at one of them with a path that isn't cheaper, because that state is already covered by its own search. The states visited in the second part are only remembered in a table of a fixed size (`tablesize`), where the new ones replace the old ones.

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

**How it works**: reading a single state from a disk is much slower than from memory, so looking for each new state among the known ones isn't possible. Everything is organized to read and write long sequences instead:

 1. The states are split in groups by their hash, and each group has its own files. A group that doesn't fit in memory is split in two
 2. Each thread loads the closed states of one group, and expands its open states with an `f` up to a limit. The neighbours that belong to the same group are expanded too
 3. The neighbours of the other groups are added to the files of their groups without checking if they are already known. The check is done for all of them together, when their group is loaded
 4. When there is little left to expand within the limit, the limit is raised. The open states over the limit are in separate files, that aren't read until they are needed

A state that was expanded with an expensive path is expanded again if a cheaper one arrives, and the search ends when no open state can lead to a better path than the one found. The expanded states are also written one after the other with the position of the previous one in the path, and at the end these files are followed backwards from the goal.

For example, on the alignment of proteins with a gap penalty of 3, with 4 threads, states of 128 bits and the cost of a quick weighted search as `upperbound`:

| Time and peak memory of the process | `parallel_astar`    | `disk_astar`    | `maxmemory` |
|:----------------------------------- |:------------------- |:--------------- |:----------- |
| 8 proteins                          | 2 min, 2.1 GB       | 3 min, 0.9 GB   | 500 MB      |
| 9 proteins                          | 14 min, 7.5 GB      | 21 min, 1.1 GB  | 500 MB      |
| 10 proteins                         | more than 14 GB     | 87 min, 2.6 GB  | 2 GB        |

The peak of `parallel_astar` also depends on how often Julia collects the garbage: with 8 proteins it can be twice as high, and the search faster, if there is a lot of free memory (see the [sequence alignment example](examples/alignment.md)).

The memory of `disk_astar` doesn't grow with the search: with 10 proteins it was the same from the first quarter of an hour to the end. About 0.6 GB of it are of Julia and the tables of the heuristic. The files took up to 23 GB, but in total it wrote 290 GB, because each path to a state is written before knowing if it is useful.

  - **Good fit**: long searches where many paths lead to the same states, or where `neighbours`, `heuristic` and `cost` take most of the time. See the [sequence alignment example](examples/alignment.md)
  - **Bad fit**: searches that fit in memory, where `parallel_astar` is faster, and puzzles where generating a state is very fast and `memory_bounded_astar` or `parallel_idastar` are enough. It is also slow when only a few states can be expanded at the same time, such as in a long corridor: the group of each one has to be read from the disk

The states need a fixed size (see [Choosing the State](@ref)), and the functions of the problem have to be [thread safe](@ref "Thread Safety"). A solid state drive is recommended. The files aren't a way to save the search: they are deleted at the end, and if Julia is closed the search has to start again.

`maxmemory` doesn't include Julia itself and the data of your functions, such as the tables of the heuristic. The operating system also keeps a part of the files in the free memory to read them faster, but it releases it when something else needs it.

## IDA*

[`idastar`](@ref) finds paths with the same cost as `astar` with a nearly constant amount of memory, by repeating a depth first search with an increasing limit on the estimated total cost. The price is visiting the same states many times.

**How it works**: a depth first search follows one path at a time, so it only has to remember that path and the neighbours of its states. By itself it could go on forever in the wrong direction, so there is a limit on `f`:

 1. The first limit is the estimated cost of the start
 2. The depth first search goes back every time that `f` is over the limit, and takes note of the lowest `f` that it had to leave out
 3. If the goal isn't found, that value is the new limit, and the search starts again from the beginning

A limit is never higher than the cost of the best path, if the heuristic is optimistic, so the first path found is the best one. Starting again seems a waste, but on puzzles each iteration usually visits several times the states of the previous one, so most of the time is spent in the last ones.

  - **Good fit**: puzzles where every move costs the same and the heuristic is strong. See the [15-Puzzle example](examples/15puzzle.md)
  - **Bad fit**: large grids and mazes, where many paths lead to the same states, and problems where the costs are almost all different, because every limit adds just a few states. On a 100x100 maze with random costs `astar` needs 2 ms, while `idastar` doesn't finish in 3 seconds

It remembers a limited number of visited states (`tablesize`) to reduce the repeated work.

## Parallel IDA*

[`parallel_idastar`](@ref) splits each iteration of `idastar` among more threads. Start Julia with `julia --threads=auto`, or with the number of threads to use:

```julia
result = parallel_idastar(neighbours, start, goal; heuristic = h)
```

**How it works**: one thread starts the depth first search from the start, and the others wait. When a thread has nothing to do, a busy one gives it one of the states that it still has to visit: the closest to the start, that usually has the most work below it. Each thread then goes on by itself, so they communicate very little. An iteration ends when all the threads have finished, and the lowest `f` that any of them left out is the next limit. Within an iteration every goal is as good as the others, so the first one found by any thread ends the search.

  - **Good fit**: the same problems as `idastar`, if they take at least some milliseconds. With 4 threads on 4 cores it is about 3 times faster on hard 15 puzzles, and slightly faster than `parallel_astar` with much less memory. See the [15-Puzzle example](examples/15puzzle.md)
  - **Bad fit**: problems where many paths lead to the same states, even if the ones remembered by `idastar` are enough to avoid most of the repeated visits. Each thread only remembers the states that it visited itself: on a 60x60 grid without obstacles 4 threads expand almost 4 times the states of one, and take longer

The functions of the problem have to be [thread safe](@ref "Thread Safety").

The cost of the path is the same each time, if the heuristic is optimistic. The path itself and the number of expanded states can change, because they depend on which thread finds a goal first.

## Uninformed Searches

They don't use the costs and the heuristic to choose the path, and have a `maxdepth` argument to limit the number of steps of the path. The `cost` of the result is the total one of the path that they found, computed with your `cost` function: by default it is the number of steps, while with costs that aren't all the same a cheaper path could exist. With a `maxcost` or an `upperbound` they only find paths within the limit, but they might explore a state more than once.

### Breadth First Search

[`breadthfirst`](@ref) explores all the states at the same depth before going further, so the path has the fewest steps. It has to store all the states that it finds.

**How it works**: the open set is a queue. The state that was found first is expanded first, and its new neighbours go to the end. So the start comes first, then all the states at one step from it, then the ones at two steps, and so on. When the goal comes out of the queue, all the shorter paths have already been tried.

  - **Good fit**: problems where all the moves cost the same, there is no heuristic and the goal is a few steps away or the states are few
  - **Bad fit**: problems with a heuristic, where `astar` explores fewer states, or with a goal state and no heuristic, where [`bidirectional_astar`](@ref) can find the same path much sooner

### Depth First Search

[`depthfirst`](@ref) follows a path as far as it can before trying another one. It returns the first path that it finds, that can be very long.

**How it works**: the open set is a stack. The state that was found last is expanded first, so the search continues from the first neighbour of the current state, then from the first neighbour of that one, and only goes back to the other neighbours when there is nothing new to explore. With a `maxdepth` it also goes back when the path has that many steps.

  - **Good fit**: problems where there are many goals and any path is fine, or where all the paths have a similar length
  - **Bad fit**: infinite state spaces without a `maxdepth`, where it might never end, and problems where the path has to be short

With `enable_closedset = false` it only stores the current path and the neighbours of its states, but it explores a state again each time that it finds it, and without a `maxdepth` it never ends if it enters a loop.

### Iterative Deepening

[`iterative_deepening`](@ref) finds a path with the fewest steps like `breadthfirst`, but it can do it with the memory of `depthfirst`.

**How it works**: it repeats `depthfirst` with a `maxdepth` of 0, 1, 2 and so on, until it finds the goal. It is the same idea as `idastar`, with the number of steps instead of the estimated total cost. The states near the start are visited many times, but when each state has many neighbours most of the states are at the last depth, so the repeated work is a small part of the total.

  - **Good fit**: problems for `breadthfirst` that don't fit in memory, with `enable_closedset = false`
  - **Bad fit**: problems where many paths lead to the same states, or long corridors, where each step adds only a few new states: the repeated visits are then most of the work

By default it also has a closed set, that avoids most of the repeated visits in the same iteration but needs as much memory as `breadthfirst`. Without it, if the goal can't be reached and the state space has loops, it never ends.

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
