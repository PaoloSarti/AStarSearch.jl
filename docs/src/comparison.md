# Comparison with Node and Python

The same problems solved by AStarSearch.jl and by A* libraries for Node ([a-star](https://www.npmjs.com/package/a-star) and [ngraph.path](https://www.npmjs.com/package/ngraph.path)) and Python ([astar](https://pypi.org/project/astar/) and [networkx](https://networkx.org)). Every solution that was found has the same cost in all the libraries.

![Time to solve the 15 puzzles of the table, on a logarithmic scale](examples/comparison.png)

| Problem                        | AStarSearch.jl | ngraph.path (Node) | a-star (Node) | astar (Python) | networkx (Python) |
|:------------------------------ | --------------:| ------------------:| -------------:| --------------:| -----------------:|
| Collatz from 523               |         213 µs |             694 µs |       1.97 ms |        4.81 ms |                   |
| Collatz from 8765              |         527 ms |              1.2 s |        > 30 s |          3.4 s |                   |
| 15 puzzle, 20 moves            |          16 µs |              78 µs |        139 µs |         366 µs |                   |
| 15 puzzle, 30 moves            |          42 µs |             555 µs |        1.9 ms |        3.86 ms |                   |
| 15 puzzle, 40 moves            |        3.67 ms |            69.7 ms |        874 ms |          1.3 s |                   |
| 15 puzzle, 42 moves            |        27.6 ms |             301 ms |        17.0 s |          4.2 s |                   |
| 15 puzzle, 44 moves            |        78.1 ms |              1.0 s |        > 30 s |         23.9 s |                   |
| 15 puzzle, 46 moves            |        61.8 ms |              1.2 s |        > 30 s |          6.4 s |                   |
| 15 puzzle, 52 moves            |         472 ms |              3.1 s |        > 30 s |         > 30 s |                   |
| 15 puzzle, 56 moves            |          1.2 s |             14.7 s |        > 30 s |         > 30 s |                   |
| 15 puzzle, 62 moves            |          3.8 s |             > 30 s |        > 30 s |         > 30 s |                   |
| Random dense graph, 1000 nodes |        7.02 ms |            17.1 ms |        149 ms |         392 ms |            541 ms |
| Random dense graph, 3000 nodes |        60.7 ms |             197 ms |         1.7 s |          3.8 s |             4.1 s |
| Worst-case graph, 1000 nodes   |        20.8 ms |            26.3 ms |         5.1 s |         16.4 s |            544 ms |
| Worst-case graph, 3000 nodes   |         343 ms |             233 ms |        > 30 s |         > 30 s |             7.0 s |

Measured with the `astar` of version 0.9.0, that on these problems is as fast as the current one, using Julia 1.13, Node 22 and Python 3.13 on a virtual machine with a 2.1 GHz Intel Xeon. The times change with the machine, and between runs.

## The Problems

  - **Collatz**: from a number to 1, where each step is either halving an even number or going from `n` to `3n + 1`
  - **15 puzzle**: boards with a known number of moves, with the linear conflict heuristic of the [15-puzzle example](examples/15puzzle.md)
  - **Random dense graph**: every node is linked to all the others, with random costs
  - **Worst-case graph**: every node is linked to all the others, and going from `i` to `j` costs `(i - j)^2`, so that each expansion finds a cheaper path to all the remaining nodes

## How to Read the Results

  - The compilation in Julia, and the first run in Node, are not included. For a single small problem in a new process, starting Julia takes longer than the search
  - Part of the difference on the 15 puzzle comes from the order in which states with the same estimated cost are expanded, not from the language: on the board with 46 moves AStarSearch.jl expands 83989 states and ngraph.path 290625. For each expanded state, AStarSearch.jl is about 4 to 7 times faster than ngraph.path on the boards from 40 to 62 moves
  - `a-star` and `astar` do an amount of work proportional to the number of open states when they find a cheaper path to one of them, so they slow down as the search grows
  - The heuristics have the same values everywhere, but boards are represented in the way that suits each language: an integer in Julia, a string in Node and bytes in Python. Linear conflict reads the cost of each row and column from tables computed before the search, whose time is not included
  - The heuristic matters as much as the language: with the previous one, that only counted neighbour tiles to swap, the board with 46 moves took 238 ms in Julia, 5.4 s with ngraph.path and more than 30 s with the other two
  - ngraph.path is made for graphs in memory. Here it uses a small adapter that generates the states when they are visited
  - networkx needs the whole graph in memory, so it only solves the dense graphs. Building the graph is not included in its time
  - Memory: Julia starts from about 360 MB for the process, more than Node and Python, but it grows less than Node. The board with 62 moves takes 1.0 GB, while ngraph.path uses 2.6 GB before the timeout

## Running the Comparison

With `npm` and [uv](https://docs.astral.sh/uv/) installed, on Linux or macOS:

```
julia benchmark/compare.jl
```

It takes about 15 minutes, and also prints the expanded states and the memory. A shorter timeout and the kinds of problems can be chosen, for example `julia benchmark/compare.jl 5 15puzzle`. The problems are listed in `benchmark/problems.txt`.
