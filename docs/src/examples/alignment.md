# Sequence Alignment Example

Proteins that have the same origin are similar, but in millions of years some of their residues (the letters of the sequence) changed, and others were added or removed. An alignment writes each protein in a row, and adds gaps so that the residues in a column match as well as possible. This is the beginning of the best one for four globins, the proteins that carry the oxygen:

```
MYG_ESCGI   V-LSDAEWQLVLNIWAKVEADVAGHGQDILIRLFKGHPETLEKFDKFKHLKTEAEMKASEDLKKHGNTVLTALGGILKKK
HBA_PONPY   V-LSPADKTNVKTAWGKVGAHAGDYGAEALERMFLSFPTTKTYFPHF-DL-SHG----SAQVKDHGKKVADALTNAVAHV
HBB_ORNAN   VHLSGGEKSAVTNLWGKV--NINELGGEALGRLLVVYPWTQRFFEAFGDLSSAGAVMGNPKVKAHGAKVLTSFGDALKNL
MYG_MUSAN   V---DWEK--VNSVWSAVESDLTAIGQNILLRLFEQYPESQNHFPKFKNK-SLGELKDTADIKAQADTVLSALGNIVKKK
```

The same alignment in colors, darker where more proteins have the same residue:

![The first 60 columns of the alignment of four globins](./alignment.png)

!!! tip "Speed"
    `astar` expands about 33,000 states per second, each one with up to 255 neighbours: it aligns 8 proteins with a gap penalty of 5 after 31,693 of them, in 1 s. `parallel_astar` expands about 130,000 per second with 4 threads. See [Speed](../speed.md) for the computer and the other puzzles.

With two sequences it only takes a small table. With more of them the table is too large, about 10^17 entries for 8 globins, but it is also a shortest path problem, where A\* only visits a tiny part of it. It is different from the puzzles: the moves have many different costs, there are up to 255 of them in each state, and a huge number of paths leads to the same states.

This puzzle is in the [puzzles package](../puzzles.md), as `Alignment`. The complete code can be found in [`alignment.jl`](https://github.com/PaoloSarti/AStarSearch.jl/blob/main/lib/AStarSearchPuzzles/src/alignment.jl).

## Costs

The usual score of an alignment, that is better when it's higher, is the sum over all the pairs of rows: each pair of residues has the score of a table, here BLOSUM62, and each residue next to a gap has a penalty. The search needs costs that are never negative and are lower when the alignment is better, so:

  - A pair of residues costs 12 minus its score, that is at most 11
  - A residue next to a gap costs the penalty plus 6, half of 12
  - Two gaps cost nothing

This adds 6 for each residue in each pair of rows, no matter how they are aligned. So the best alignment is the same, and its score can be computed from the cost.

Each gap costs the same, also when it is next to another one. Many biology programs use a lower penalty to make a gap longer: it would need to know the previous column too, so it isn't in this example.

## State Representation

The state is how many residues of each sequence are already aligned, 8 bits for each one in a single integer. So there can be up to 8 sequences, with up to 255 residues.

## Moves

A move adds a column to the alignment. Each sequence puts there its next residue or a gap, so there are ``2^n - 1`` moves with ``n`` sequences. In an integer each move is just a sum. The cost looks at the residues of the new column.

## Heuristic from Pairs

The cost is a sum over all the pairs of sequences, and each pair costs at least as much as if it was aligned alone. A table has the cost to align what is left of two sequences, for all the positions. It takes less than a millisecond for each pair, and the sum of all the pairs is an optimistic and consistent heuristic.

## Heuristic from Triples

Three sequences aligned together cost at least as much as their three pairs alone, because a gap that is good for a pair can be bad for another one. So the tables of three sequences give better estimates, and they are still small: 3 million entries for globins. They are filled in the same way as for two sequences, with 7 moves, in about 0.01 seconds each.

The costs of more tables can be added only if no pair is counted twice. With 4 sequences it means a single triple and the three pairs that are left, but with 7 sequences it's possible to cover all the 21 pairs with 7 triples.

There are many ways to choose the triples. The best ones are those that add the most to the estimate of their pairs, at the start of the search. With up to 8 sequences it is possible to try all the choices.

Another way is to use all the triples, and to divide the sum by the number of times that each pair is counted. It is better with 4 and 5 sequences, but with 6 or more choosing the triples usually explores fewer states, and it always has fewer tables to read. Taking the highest of the two saves only a few more states and takes more time.

These are the states explored by `astar` and the time, for the first proteins in the example. The tables of the triples take up to 0.3 seconds with 4 threads, and are included:

| Proteins | Gap penalty | Pairs                | Triples        |
|:-------- |:----------- |:-------------------- |:-------------- |
| 4        | 8           | 920, 0.001 s         | 296, 0.03 s    |
| 6        | 8           | 7,467, 0.04 s        | 860, 0.08 s    |
| 8        | 8           | 60,791, 2.3 s        | 2,103, 0.4 s   |
| 8        | 5           | not finished in 40 s | 31,693, 1.3 s  |

## Solving It

```julia
using AStarSearch, AStarSearchPuzzles
using AStarSearchPuzzles.AlignmentPuzzle: score, showalignment

problem = Alignment(["VLSPADKTNVKTAW", "VHLSGGEKSAVTNL", "VDWEKVNSVWSAV"]; gap = 8)
result = solve(problem)
score(problem, result.cost)
showalignment(problem, result.path; names = ["HBA", "HBB", "MYG"])
```

The default heuristic is the one from triples. To use the pairs instead:

```julia
using AStarSearchPuzzles.AlignmentPuzzle: pairheuristic

solve(problem; heuristic = pairheuristic(problem))
```

A lower penalty for the gaps makes the problem harder, because there are more alignments with nearly the same cost.

## Choosing the Algorithm

Time to align the globins with the heuristic from triples, without the tables:

| Search                                      | 8 proteins, gap 5 | 6 proteins, gap 3 | 8 proteins, gap 4 |
|:------------------------------------------- |:----------------- |:----------------- |:----------------- |
| `astar`                                     | 1.0 s             | 2.1 s             | 6.8 s             |
| `anytime_astar`, `weight = 1.02`            | 0.7 s             | 2.1 s             | 5.9 s             |
| `parallel_astar`, 4 threads                 | 0.3 s             | 0.6 s             | 1.5 s             |
| `bidirectional_astar`                       | 2.4 s             | 4.6 s             | 14 s              |
| `idastar`                                   | more than 30 s    | more than 30 s    |                   |
| `astar`, `weight = 1.01` (not the best one) | 0.008 s           | 0.002 s           | 0.008 s           |

  - [`parallel_astar`](@ref) is about 4 times faster than `astar`, but it isn't worth it when the search only takes a few milliseconds
  - A [`weight`](@ref astar) just over 1 is enough. The heuristic is already more than 99% of the cost, and with 1.01 the cost is less than 0.05% more than the best one. Higher weights don't make it much faster, and the alignments are worse
  - [`idastar`](@ref) is a bad fit, because many paths lead to the same states and the costs are almost all different
  - [`bidirectional_astar`](@ref) needs to know from which cells a cell can be reached: `solve` passes it `previouscolumns`. It's slower than `astar` because the heuristic is strong

### Saving Memory

Each explored state has up to 255 neighbours, and most of them are too expensive to be in the best alignment, but `astar` can't know it and stores them all: with 8 proteins and a penalty of 5 it explores 31,693 states, and more than 900,000 are left in the open set.

[`anytime_astar`](@ref) ignores the states that can't improve the best path found. If it starts from a low weight, that path is good from the beginning and nearly all the useless states are never stored. The default of 3 doesn't save any memory here, because the first path is too far from the best one:

```julia
solve(problem, anytime_astar; weight = 1.02)
```

| Proteins | Gap penalty | Memory of `astar` | Memory of `anytime_astar`, `weight = 1.02` |
|:-------- |:----------- |:----------------- |:------------------------------------------ |
| 8        | 5           | 70 MB             | 18 MB                                      |
| 8        | 4           | 454 MB            | 75 MB                                      |
| 7        | 3           | 798 MB            | 254 MB                                     |

`astar` can do the same if it already knows an alignment, whose cost is the [`upperbound`](@ref "Starting from a Known Path"). A search with a `weight` finds a good one in a few milliseconds:

```julia
heuristic = AStarSearchPuzzles.heuristic(problem) # to make the tables only once
known = solve(problem; heuristic, weight = 1.02)
better = solve(problem; heuristic, upperbound = known.cost)
```

With 8 proteins and a penalty of 5, this leaves 116,000 states in the open set instead of 913,000.

With 8 proteins and a penalty of 3 the same bound also makes the search fit in memory. With 4 threads, `parallel_astar` finds the best alignment, that costs 43,075, in 73 seconds with 4.1 GB. A part of that memory is garbage that Julia hasn't collected yet: with `julia --threads=4 --heap-size-hint=2G` it takes 88 seconds and 2.8 GB.

```julia
known = solve(problem; heuristic, weight = 1.02)
best = solve(problem, parallel_astar; heuristic, upperbound = known.cost)
```

Harder problems, such as more proteins or a lower penalty, can need more memory than there is. [`disk_astar`](@ref) keeps the states on the disk, so the limit becomes the time. It needs about 3 minutes for this one, with a `maxmemory` of 500 MB:

```julia
best = solve(
  problem,
  disk_astar;
  heuristic,
  upperbound = known.cost,
  folder = "/data",
  maxmemory = 500 * 10^6,
)
```

## References

  - Carrillo, H. and Lipman, D. (1988). [The Multiple Sequence Alignment Problem in Biology](https://doi.org/10.1137/0148063). SIAM Journal on Applied Mathematics 48(5), 1073-1082
  - Ikeda, T. and Imai, H. (1994). [Fast A\* Algorithms for Multiple Sequence Alignment](https://doi.org/10.11234/gi1990.5.90). Genome Informatics 5, 90-99
  - Kobayashi, H. and Imai, H. (1998). [Improvement of the A\* Algorithm for Multiple Sequence Alignment](https://doi.org/10.11234/gi1990.9.120). Genome Informatics 9, 120-130
  - Colbourn, C. J. and Kumar, S. (2007). [Lower bounds on multiple sequence alignment using exact 3-way alignment](https://doi.org/10.1186/1471-2105-8-140). BMC Bioinformatics 8, 140
  - Henikoff, S. and Henikoff, J. G. (1992). [Amino acid substitution matrices from protein blocks](https://doi.org/10.1073/pnas.89.22.10915). Proceedings of the National Academy of Sciences 89(22), 10915-10919

Carrillo and Lipman show that the best alignment of each pair limits the cost of the complete one. Ikeda and Imai use the pairs as the heuristic of A\*, and Kobayashi and Imai larger groups of sequences, for example with the average over all of them. Choosing triples without a pair in common is in Colbourn and Kumar, that compute the limit for the complete sequences: here their tables are the heuristic of the search. The paper finds a good choice with a local search, while with up to 8 sequences the example tries them all.

The proteins come from [UniProt](https://www.uniprot.org), under the CC BY 4.0 license. The initial methionine, that is removed from the real proteins, is left out.
