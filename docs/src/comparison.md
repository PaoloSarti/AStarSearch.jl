# Comparison with Node and Python

The same problems solved by AStarSearch.jl and by A* libraries for Node ([a-star](https://www.npmjs.com/package/a-star) and [ngraph.path](https://www.npmjs.com/package/ngraph.path)) and Python ([astar](https://pypi.org/project/astar/) and [networkx](https://networkx.org)). Every solution that was found has the same cost in all the libraries.

| Problem                        | AStarSearch.jl | ngraph.path (Node) | a-star (Node) | astar (Python) | networkx (Python) |
|:------------------------------ | --------------:| ------------------:| -------------:| --------------:| -----------------:|
| Collatz from 523               |         221 µs |             360 µs |       2.35 ms |         4.6 ms |                   |
| Collatz from 8765              |         422 ms |              1.4 s |        > 30 s |          3.3 s |                   |
| 15 puzzle, 20 moves            |          14 µs |             140 µs |        148 µs |         667 µs |                   |
| 15 puzzle, 30 moves            |          98 µs |             722 µs |       2.69 ms |        6.54 ms |                   |
| 15 puzzle, 40 moves            |        6.78 ms |             145 ms |        837 ms |          2.1 s |                   |
| 15 puzzle, 42 moves            |         117 ms |              2.2 s |        > 30 s |         > 30 s |                   |
| 15 puzzle, 44 moves            |         718 ms |              4.3 s |        > 30 s |         > 30 s |                   |
| 15 puzzle, 46 moves            |         238 ms |              5.4 s |        > 30 s |         > 30 s |                   |
| 15 puzzle, 52 moves            |          5.2 s |             > 30 s |        > 30 s |         > 30 s |                   |
| Random dense graph, 1000 nodes |         7.2 ms |            17.2 ms |        160 ms |         340 ms |            352 ms |
| Random dense graph, 3000 nodes |        66.3 ms |             175 ms |         1.9 s |          3.7 s |             3.9 s |
| Worst-case graph, 1000 nodes   |        18.1 ms |            22.3 ms |         5.0 s |         13.3 s |            575 ms |
| Worst-case graph, 3000 nodes   |         364 ms |             267 ms |        > 30 s |         > 30 s |             6.8 s |

Measured with the version after 0.8.0, that is much faster than 0.8.0 on the 15 puzzle, using Julia 1.13, Node 22 and Python 3.13 on a virtual machine with a 2.1 GHz Intel Xeon. The times change with the machine, and between runs.

## The Problems

  - **Collatz**: from a number to 1, where each step is either halving an even number or going from `n` to `3n + 1`
  - **15 puzzle**: boards with a known number of moves, with the heuristic of the [compact representation](examples/15puzzle.md)
  - **Random dense graph**: every node is linked to all the others, with random costs
  - **Worst-case graph**: every node is linked to all the others, and going from `i` to `j` costs `(i - j)^2`, so that each expansion finds a cheaper path to all the remaining nodes

## How to Read the Results

  - The compilation in Julia, and the first run in Node, are not included. For a single small problem in a new process, starting Julia takes longer than the search
  - Part of the difference on the 15 puzzle comes from the order in which states with the same estimated cost are expanded, not from the language: on the board with 46 moves AStarSearch.jl expands 272037 states and ngraph.path 1171680. For each expanded state, AStarSearch.jl is about 4 to 7 times faster than ngraph.path on the boards from 40 to 52 moves
  - `a-star` and `astar` do an amount of work proportional to the number of open states when they find a cheaper path to one of them, so they slow down as the search grows
  - The heuristics have the same values everywhere, but boards are represented in the way that suits each language: an integer in Julia, a string in Node and bytes in Python
  - ngraph.path is made for graphs in memory. Here it uses a small adapter that generates the states when they are visited
  - networkx needs the whole graph in memory, so it only solves the dense graphs. Building the graph is not included in its time
  - Memory: Julia starts from about 340 MB for the process, more than Node and Python, but it grows less than Node. The board with 52 moves takes 1.2 GB, while ngraph.path uses 2.6 GB before the timeout

## Running the Comparison

With `npm` and [uv](https://docs.astral.sh/uv/) installed, on Linux or macOS:

```
julia benchmark/compare.jl
```

It takes about 10 minutes, and also prints the expanded states and the memory. A shorter timeout and the kinds of problems can be chosen, for example `julia benchmark/compare.jl 5 15puzzle`. The problems are listed in `benchmark/problems.txt`.
