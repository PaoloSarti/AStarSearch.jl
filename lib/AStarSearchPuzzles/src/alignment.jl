# Multiple sequence alignment
#
# Proteins that have the same origin are similar, but in millions of years some of their residues
# (the letters of the sequence) changed, and others were added or removed. An alignment writes each
# protein in a row, and adds gaps so that the residues in a column match as well as possible:
#
#   V-DWEKVNSVWSAV
#   VLSPADKTNVKTAW
#   VHLSGGEKSAVTNL
#
# The best alignment of two sequences is easy to find with a table. With more of them the table is
# too large, but it is also a shortest path problem, where A* only visits a small part of it.

module AlignmentPuzzle

import ..AStarSearchPuzzles: Puzzle
import ..AStarSearchPuzzles: goal, heuristic, moves, neighbours, options, showstate, start

# ---- Scores ----

const RESIDUES = "ARNDCQEGHILKMFPSTWYV"

# BLOSUM62: how likely it is that a residue replaces another one. Higher is better
const BLOSUM62 = [
  4 -1 -2 -2 0 -1 -1 0 -2 -1 -1 -1 -1 -2 -1 1 0 -3 -2 0
  -1 5 0 -2 -3 1 0 -2 0 -3 -2 2 -1 -3 -2 -1 -1 -3 -2 -3
  -2 0 6 1 -3 0 0 0 1 -3 -3 0 -2 -3 -2 1 0 -4 -2 -3
  -2 -2 1 6 -3 0 2 -1 -1 -3 -4 -1 -3 -3 -1 0 -1 -4 -3 -3
  0 -3 -3 -3 9 -3 -4 -3 -3 -1 -1 -3 -1 -2 -3 -1 -1 -2 -2 -1
  -1 1 0 0 -3 5 2 -2 0 -3 -2 1 0 -3 -1 0 -1 -2 -1 -2
  -1 0 0 2 -4 2 5 -2 0 -3 -3 1 -2 -3 -1 0 -1 -3 -2 -2
  0 -2 0 -1 -3 -2 -2 6 -2 -4 -4 -2 -3 -3 -2 0 -2 -2 -3 -3
  -2 0 1 -1 -3 0 0 -2 8 -3 -3 -1 -2 -1 -2 -1 -2 -2 2 -3
  -1 -3 -3 -3 -1 -3 -3 -4 -3 4 2 -3 1 0 -3 -2 -1 -3 -1 3
  -1 -2 -3 -4 -1 -2 -3 -4 -3 2 4 -2 2 0 -3 -2 -1 -2 -1 1
  -1 2 0 -1 -3 1 1 -2 -1 -3 -2 5 -1 -3 -1 0 -1 -3 -2 -2
  -1 -1 -2 -3 -1 0 -2 -3 -2 1 2 -1 5 0 -2 -1 -1 -1 -1 1
  -2 -3 -3 -3 -2 -3 -3 -3 -1 0 0 -3 0 6 -4 -2 -2 1 3 -1
  -1 -2 -2 -1 -3 -1 -1 -2 -2 -3 -3 -1 -2 -4 7 -1 -1 -4 -3 -2
  1 -1 1 0 -1 0 0 0 -1 -2 -2 0 -1 -2 -1 4 1 -3 -2 -2
  0 -1 0 -1 -1 -1 -1 -2 -2 -1 -1 -1 -1 -2 -1 1 5 -2 -2 0
  -3 -3 -4 -4 -2 -2 -3 -2 -2 -3 -2 -3 -1 1 -4 -3 -2 11 2 -3
  -2 -2 -2 -3 -2 -1 -2 -3 2 -1 -1 -2 -1 3 -3 -2 -2 2 7 -1
  0 -3 -3 -3 -1 -2 -2 -3 -3 3 1 -2 1 -1 -2 -2 0 -3 -1 4
]

# The search needs costs that aren't negative and are lower when the alignment is better. So a pair
# of residues costs 12 minus its score, and a residue next to a gap costs the penalty of the gap
# plus 6. This adds 6 for each residue, no matter how they are aligned: the best alignment is the
# same, and its score can be computed from the cost
const OFFSET = 12
const SUBSTITUTION = Int32.(OFFSET .- BLOSUM62)

# ---- State representation ----

# How many residues of each sequence are already aligned, 8 bits for each sequence. So there can be
# up to 8 sequences, with up to 255 residues
const Cell = UInt64

aligned(cell::Cell, i) = (cell >> 8(i - 1)) % Int & 0xff

pack(counts) = foldr((count, cell) -> cell << 8 | Cell(count), counts; init = zero(Cell))

"""
    Alignment(sequences; gap = 8)

The best alignment of 2 to 8 proteins, with up to 255 residues each: write them in rows, adding gaps so
that the residues in the same column match as well as possible. The score of each pair of residues is
from the BLOSUM62 table, and `gap` is the penalty of a residue next to a gap: the lower it is, the
harder is the problem. There are some proteins in `AStarSearchPuzzles.AlignmentPuzzle.GLOBINS`, as
pairs of names and sequences.

A state is how many residues of each sequence are already aligned, in a `UInt64`. The heuristic is made
of the exact costs to align the sequences in groups of three and two. A move is a string with a column
of the alignment, and these functions of `AStarSearchPuzzles.AlignmentPuzzle` read the whole solution:

  - `score(puzzle, result.cost)`: the usual score, that is better when it is higher
  - `rows(puzzle, result.path)`: a string for each sequence, with a `-` for each gap
  - `showalignment(puzzle, result.path; names)`: prints them

`bidirectional_astar` also needs `predecessors = cell -> previouscolumns(puzzle, cell)`.

```julia
puzzle = Alignment(["VLSPADKTNVKTAW", "VHLSGGEKSAVTNL", "VDWEKVNSVWSAV"])
moves(puzzle, solve(puzzle).path)
```
"""
struct Alignment <: Puzzle
  sequences::Vector{Vector{Int}} # the residues as their positions in RESIDUES
  gapcost::Int32
  start::Cell
  goal::Cell
end

function Alignment(sequences; gap = 8)
  2 <= length(sequences) <= 8 || throw(ArgumentError("expected from 2 to 8 sequences"))
  all(s -> length(s) <= 255, sequences) ||
    throw(ArgumentError("a sequence has more than 255 residues"))
  numbers = map(sequences) do sequence
    return map(collect(sequence)) do residue
      number = findfirst(residue, RESIDUES)
      isnothing(number) && throw(ArgumentError("unknown residue '$residue'"))
      return number
    end
  end
  return Alignment(numbers, gap + OFFSET ÷ 2, 0, pack(length.(sequences)))
end

# ---- Moves ----

# A 1 for each sequence that satisfies the condition
flags(condition, problem::Alignment) =
  sum(i -> Cell(condition(i)) << 8(i - 1), eachindex(problem.sequences))

# All the ways to choose at least one of the sequences that have a 1 in `available`
function choices(available::Cell)
  chosen = Vector{Cell}(undef, 2^count_ones(available) - 1)
  next = available
  for n in eachindex(chosen)
    chosen[n] = next
    next = (next - 1) & available
  end
  return chosen
end

# A move adds a column: each sequence puts there either its next residue or a gap, but at least one
# has a residue
function columns(problem::Alignment, cell::Cell)
  unfinished = flags(i -> aligned(cell, i) < aligned(problem.goal, i), problem)
  next = choices(unfinished)
  next .+= cell
  return next
end

# The opposite, that is only needed to search from the goal
function previouscolumns(problem::Alignment, cell::Cell)
  started = flags(i -> aligned(cell, i) > 0, problem)
  return cell .- choices(started)
end

# The sum of the costs of all the pairs of sequences. Two gaps cost nothing
function columncost(problem::Alignment, from::Cell, to::Cell)
  sequences = problem.sequences
  moved = to - from
  residues = count_ones(moved)
  cost = residues * (length(sequences) - residues) * problem.gapcost
  while moved != 0
    i = trailing_zeros(moved) >> 3 + 1
    moved &= moved - 1
    residue = sequences[i][aligned(to, i)]
    others = moved
    while others != 0
      j = trailing_zeros(others) >> 3 + 1
      others &= others - 1
      cost += SUBSTITUTION[sequences[j][aligned(to, j)], residue]
    end
  end
  return Int(cost)
end

# ---- Heuristics ----

# The cost of the best alignment of what is left of two sequences, for all the positions. The last
# row and column are only there to avoid checking where the sequences end
const UNREACHABLE = Int32(10^9)

function costtable(a, b, gapcost)
  costs = fill(UNREACHABLE, length(a) + 2, length(b) + 2)
  costs[end - 1, end - 1] = 0
  for j = (length(b) + 1):-1:1, i = (length(a) + 1):-1:1
    i > length(a) && j > length(b) && continue
    match = i > length(a) || j > length(b) ? UNREACHABLE : SUBSTITUTION[a[i], b[j]]
    costs[i, j] =
      min(costs[i + 1, j + 1] + match, costs[i + 1, j] + gapcost, costs[i, j + 1] + gapcost)
  end
  return costs
end

# The same for three sequences
function costtable(a, b, c, gapcost)
  costs = fill(UNREACHABLE, length(a) + 2, length(b) + 2, length(c) + 2)
  # these residues are never used, because the costs next to them are too high
  a, b, c = [a; 1], [b; 1], [c; 1]
  gaps = Int32(2gapcost)
  @inbounds for k in reverse(eachindex(c)), j in reverse(eachindex(b))
    bc = SUBSTITUTION[b[j], c[k]]
    # all the moves, except the one that only takes a residue of `a`: the entries of the table
    # don't depend on each other, so the processor can compute more of them together
    @simd ivdep for i in eachindex(a)
      ab, ac = SUBSTITUTION[a[i], b[j]], SUBSTITUTION[a[i], c[k]]
      costs[i, j, k] = min(
        costs[i + 1, j + 1, k + 1] + ab + ac + bc,
        costs[i + 1, j + 1, k] + ab + gaps,
        costs[i + 1, j, k + 1] + ac + gaps,
        costs[i, j + 1, k + 1] + bc + gaps,
        costs[i, j + 1, k] + gaps,
        costs[i, j, k + 1] + gaps,
      )
    end # COV_EXCL_LINE: Julia 1.10 counts it as a line that is never run
    if j == length(b) && k == length(c)
      costs[end - 1, j, k] = 0
    end
    for i = (length(a) - 1):-1:1
      costs[i, j, k] = min(costs[i, j, k], costs[i + 1, j, k] + gaps)
    end
  end
  return costs
end

struct Group{N}
  members::NTuple{N, Int}
  costs::Array{Int32, N}
end

function Group(problem::Alignment, members)
  return Group(members, costtable(problem.sequences[collect(members)]..., problem.gapcost))
end

(group::Group)(cell::Cell) =
  @inbounds Int(group.costs[map(i -> aligned(cell, i) + 1, group.members)...])

# The cost is a sum over all the pairs, so the costs of groups without a pair in common can be added
struct AlignmentHeuristic
  pairs::Vector{Group{2}}
  triples::Vector{Group{3}}
end

# The goal is always the end of the sequences, that the tables are made for
function (heuristic::AlignmentHeuristic)(cell::Cell, goal::Cell)
  cost = 0
  for group in heuristic.pairs
    cost += group(cell)
  end
  for group in heuristic.triples
    cost += group(cell)
  end
  return cost
end

makegroups(problem, groups) =
  fetch.([Threads.@spawn(Group(problem, members)) for members in groups])

function allpairs(problem::Alignment)
  n = length(problem.sequences)
  return makegroups(problem, [(i, j) for i = 1:n for j = (i + 1):n])
end

pairheuristic(problem::Alignment) = AlignmentHeuristic(allpairs(problem), [])

pairsof((i, j, k)) = ((i, j), (i, k), (j, k))

# Three sequences together cost at least as much as their three pairs: this difference is what a
# triple adds to the estimate. Choose the triples that add the most at the start, without using a
# pair twice
function tripleheuristic(problem::Alignment)
  n = length(problem.sequences)
  pairs = allpairs(problem)
  paircost = Dict(group.members => group(problem.start) for group in pairs)
  triples = makegroups(problem, [(i, j, k) for i = 1:n for j = (i + 1):n for k = (j + 1):n])
  gains = map(triples) do group
    return group(problem.start) - sum(pair -> paircost[pair], pairsof(group.members))
  end

  # try all the choices. The pairs already used are the bits of an integer
  usedbits = map(triples) do group
    return sum(1 << (8(i - 1) + j - 1) for (i, j) in pairsof(group.members))
  end
  function choose(first, used)
    best = (0, Int[])
    for t = first:length(triples)
      usedbits[t] & used == 0 || continue
      gain, others = choose(t + 1, used | usedbits[t])
      if gain + gains[t] > best[1]
        best = (gain + gains[t], [t; others])
      end
    end
    return best
  end
  _, chosen = choose(1, 0)
  used = [pair for t in chosen for pair in pairsof(triples[t].members)]
  return AlignmentHeuristic(
    filter(group -> !(group.members in used), pairs),
    triples[chosen],
  )
end

# ---- Results ----

# The usual score of an alignment, higher is better: the sum of the scores of all the pairs of
# residues minus the penalties of the gaps
function score(problem::Alignment, cost)
  residues = sum(length, problem.sequences)
  return OFFSET ÷ 2 * (length(problem.sequences) - 1) * residues - cost
end

# A string for each sequence, with a - for each gap
function rows(problem::Alignment, path)
  return map(eachindex(problem.sequences)) do i
    return join(
      aligned(from, i) == aligned(to, i) ? '-' :
      RESIDUES[problem.sequences[i][aligned(to, i)]] for
      (from, to) in zip(path, path[2:end])
    )
  end
end

function showalignment(problem::Alignment, path; names, width = 80)
  lines = rows(problem, path)
  for first = 1:width:length(lines[1])
    for (name, line) in zip(names, lines)
      println(rpad(name, 12), line[first:min(first + width - 1, end)])
    end
    println()
  end
  return nothing
end

# ---- Proteins ----

# Hemoglobins and myoglobins, that carry the oxygen in the blood and in the muscles, of different
# animals. The names are the ones of UniProt (https://www.uniprot.org), where the sequences are
# available under the CC BY 4.0 license. The initial methionine is left out
const GLOBINS = [
  "MYG_ESCGI" =>
    "VLSDAEWQLVLNIWAKVEADVAGHGQDILIRLFKGHPETLEKFDKFKHLKTEAEMKASEDLKKHGNTVLTALGGIL" *
    "KKKGHHEAELKPLAQSHATKHKIPIKYLEFISDAIIHVLHSRHPGDFGADAQAAMNKALELFRKDIAAKYKELGFQG",
  "HBA_PONPY" =>
    "VLSPADKTNVKTAWGKVGAHAGDYGAEALERMFLSFPTTKTYFPHFDLSHGSAQVKDHGKKVADALTNAV" *
    "AHVDDMPNALSALSDLHAHKLRVDPVNFKLLSHCLLVTLAAHLPAEFTPAVHASLDKFLASVSTVLTSKYR",
  "HBB_ORNAN" =>
    "VHLSGGEKSAVTNLWGKVNINELGGEALGRLLVVYPWTQRFFEAFGDLSSAGAVMGNPKVKAHGAKVLTSFGD" *
    "ALKNLDDLKGTFAKLSELHCDKLHVDPENFNRLGNVLIVVLARHFSKDFSPEVQAAWQKLVSGVAHALGHKYH",
  "MYG_MUSAN" =>
    "VDWEKVNSVWSAVESDLTAIGQNILLRLFEQYPESQNHFPKFKNKSLGELKDTADIKAQADTVLSALGNIVKKK" *
    "GSHSQPVKALAATHITTHKIPPHYFTKITTIAVDVLSEMYPSEMNAQVQAAFSGAFKIICSDIEKEYKAANFQG",
  "HBB2_TRICR" =>
    "VHLTAEDRKEIAAILGKVNVDSLGGQCLARLIVVNPWSRRYFHDFGDLSSCDAICRNPKVLAHGAKVMRSIV" *
    "EATKHLDNLREYYADLSVTHSLKFYVDPENFKLFSGIVIVCLALTLQTDFSCHKQLAFEKLMKGVSHALGHGY",
  "HBA4_SALIR" =>
    "SLSAKDKANVKAIWGKILPKSDEIGEQALSRMLVVYPQTKAYFSHWASVAPGSAPVKKHGITIMNQIDDCV" *
    "GHMDDLFGFLTKLSELHATKLRVDPTNFKILAHNLIVVIAAYFPAEFTPEIHLSVDKFLQQLALALAEKYR",
  "HBBL_RANCA" =>
    "VHWTAEEKAVINSVWQKVDVEQDGHEALTRLFIVYPWTQRYFSTFGDLSSPAAIAGNPKVHAHGKKILGAIDN" *
    "AIHNLDDVKGTLHDLSEEHANELHVDPENFRRLGEVLIVVLGAKLGKAFSPQVQHVWEKFIAVLVDALSHSYH",
  "HBAZ_HORSE" =>
    "SLTKAERTMVVSIWGKISMQADAVGTEALQRLFSSYPQTKTYFPHFDLHEGSPQLRAHGSKVAAAVGDAV" *
    "KSIDNVAGALAKLSELHAYILRVDPVNFKFLSHCLLVTLASRLPADFTADAHAAWDKFLSIVSSVLTEKYR",
]

# ---- Puzzle ----

start(problem::Alignment) = problem.start
goal(problem::Alignment) = problem.goal
neighbours(problem::Alignment, cell) = columns(problem, cell)
heuristic(problem::Alignment) = tripleheuristic(problem)
options(problem::Alignment) = (; cost = (from, to) -> columncost(problem, from, to))
moves(problem::Alignment, path) = map(join, zip(rows(problem, path)...))

# The residues before the | are already aligned
function showstate(io::IO, problem::Alignment, cell)
  lines = map(enumerate(problem.sequences)) do (i, sequence)
    residues = join(RESIDUES[residue] for residue in sequence)
    return string(
      first(residues, aligned(cell, i)),
      '|',
      residues[(aligned(cell, i) + 1):end],
    )
  end
  return print(io, join(lines, "\n"))
end

end # module
