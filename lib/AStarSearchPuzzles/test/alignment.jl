@testset "Sequence alignment" begin
  using AStarSearchPuzzles.AlignmentPuzzle:
    BLOSUM62, GLOBINS, RESIDUES, aligned, columncost, columns, pairheuristic, pairsof
  using AStarSearchPuzzles.AlignmentPuzzle:
    previouscolumns, rows, score, showalignment, tripleheuristic
  # other puzzles have a function with the same name
  pack = AStarSearchPuzzles.AlignmentPuzzle.pack

  random_sequence(rng, lengths) = String(rand(rng, RESIDUES, rand(rng, lengths)))

  # The score of an alignment from its rows, without using the costs of the example
  function rowscore(lines, gap)
    total = 0
    for i in eachindex(lines), j = 1:(i - 1), (a, b) in zip(lines[i], lines[j])
      if a != '-' && b != '-'
        total += BLOSUM62[findfirst(a, RESIDUES), findfirst(b, RESIDUES)]
      elseif a != b
        total -= gap
      end
    end
    return total
  end

  # The best score of all the alignments, computed without a search
  function bestscore(sequences, gap)
    n = length(sequences)
    scores = Dict(ntuple(zero, n) => 0)
    for cell in Iterators.product((0:length(s) for s in sequences)...)
      sum(cell) == 0 && continue
      scores[cell] = maximum(Iterators.product(ntuple(_ -> 0:1, n)...)) do moved
        previous = cell .- moved
        (sum(moved) == 0 || minimum(previous) < 0) && return typemin(Int)
        column = [moved[i] == 1 ? string(sequences[i][cell[i]]) : "-" for i = 1:n]
        return scores[previous] + rowscore(column, gap)
      end
    end
    return scores[length.(Tuple(sequences))]
  end

  # All the cells of a problem
  allcells(problem) =
    vec([pack(c) for c in Iterators.product((0:length(s) for s in problem.sequences)...)])

  @testset "Moves" begin
    @test BLOSUM62 == BLOSUM62'
    problem = Alignment(["AR", "N", "WWW"]; gap = 8)
    @test [aligned(problem.goal, i) for i = 1:3] == [2, 1, 3]
    @test problem.start == pack([0, 0, 0])
    cell = pack([1, 0, 3])
    # the third sequence is finished
    @test Set(columns(problem, cell)) == Set(pack.([[2, 0, 3], [1, 1, 3], [2, 1, 3]]))
    @test Set(previouscolumns(problem, cell)) ==
          Set(pack.([[0, 0, 3], [1, 0, 2], [0, 0, 2]]))
    @test isempty(columns(problem, problem.goal))
    @test isempty(previouscolumns(problem, problem.start))
    cells = allcells(problem)
    @test Set((a, b) for a in cells for b in columns(problem, a)) ==
          Set((a, b) for b in cells for a in previouscolumns(problem, b))
    # A, N and W: 12 minus the scores of the pairs, that are -2, -3 and -4
    @test columncost(problem, problem.start, pack([1, 1, 1])) == 36 + 2 + 3 + 4
    # A, N and a gap: a pair of residues and two with a gap
    @test columncost(problem, problem.start, pack([1, 1, 0])) == 12 + 2 + 2 * (8 + 6)
    @test columncost(problem, problem.start, pack([0, 0, 1])) == 2 * (8 + 6)
  end

  @testset "Wrong sequences" begin
    @test_throws ArgumentError Alignment(["A"])
    @test_throws ArgumentError Alignment(fill("A", 9))
    @test_throws ArgumentError Alignment(["A", "A"^256])
    @test_throws ArgumentError Alignment(["A", "a"])
    # the longest ones
    problem = Alignment(fill("W"^255, 8))
    @test problem.goal == typemax(UInt64)
    @test length(columns(problem, problem.start)) == 255
    @test columns(problem, problem.goal - 1) == [problem.goal]
  end

  @testset "The heuristics are optimistic and consistent" begin
    rng = MersenneTwister(1)
    for n = 2:5, gap in (1, 8)
      problem = Alignment([random_sequence(rng, 0:4) for _ = 1:n]; gap)
      cells = allcells(problem)
      pairs, triples = pairheuristic(problem), tripleheuristic(problem)
      for heuristic in (pairs, triples)
        # consistent and 0 in the goal, so it is also optimistic
        @test heuristic(problem.goal, problem.goal) == 0
        @test all(
          heuristic(cell, problem.goal) <=
          columncost(problem, cell, next) + heuristic(next, problem.goal) for cell in cells
          for next in columns(problem, cell)
        )
      end
      @test all(pairs(cell, problem.goal) <= triples(cell, problem.goal) for cell in cells)
    end
  end

  @testset "Each pair is in one group" begin
    for (n, triples) in ((2, 0), (3, 1), (4, 1), (5, 2), (6, 4), (7, 7), (8, 8))
      # with sequences this different every triple adds something to the estimate
      problem = Alignment([circshift(collect("ARNDCQEG"), i) for i = 1:n]; gap = 2)
      heuristic = tripleheuristic(problem)
      used = [group.members for group in heuristic.pairs]
      for group in heuristic.triples
        append!(used, pairsof(group.members))
      end
      @test sort(used) == [(i, j) for i = 1:n for j = (i + 1):n]
      @test length(heuristic.triples) <= triples
    end
  end

  @testset "Best alignments" begin
    rng = MersenneTwister(2)
    for (n, lengths) in ((2, 0:12), (3, 0:8), (4, 2:5)), gap in (1, 4, 8), _ = 1:3
      sequences = [random_sequence(rng, lengths) for _ = 1:n]
      problem = Alignment(sequences; gap)
      best = bestscore(sequences, gap)
      for heuristic in (pairheuristic(problem), tripleheuristic(problem)),
        (search, kwargs) in (
          (astar, (;)),
          (parallel_astar, (;)),
          (idastar, (;)),
          (parallel_idastar, (;)),
          (memory_bounded_astar, (; maxstates = 50)),
          (anytime_astar, (;)),
          (bidirectional_astar, (; predecessors = cell -> previouscolumns(problem, cell))),
        )

        res = solve(problem, search; heuristic, kwargs...)
        @test res.status == :success
        @test score(problem, res.cost) == best
        lines = rows(problem, res.path)
        @test replace.(lines, "-" => "") == sequences
        @test rowscore(lines, gap) == best
        @test moves(problem, res.path) == map(join, zip(lines...))
      end
    end
  end

  @testset "Globins" begin
    names, sequences = first.(GLOBINS), last.(GLOBINS)
    @test length.(sequences) == [153, 141, 146, 148, 145, 142, 146, 141]
    problem = Alignment(sequences)
    heuristic = tripleheuristic(problem)
    best = solve(problem; heuristic)
    @test score(problem, best.cost) == rowscore(rows(problem, best.path), 8) == 4469
    @test best.closedsetsize <
          solve(problem; heuristic = pairheuristic(problem)).closedsetsize ÷ 10

    weighted = solve(problem; heuristic, weight = 1.01)
    @test best.cost <= weighted.cost <= 1.01 * best.cost
    @test weighted.closedsetsize < best.closedsetsize

    text = mktemp() do _, io
      redirect_stdout(() -> showalignment(problem, best.path; names, width = 100), io)
      seekstart(io)
      return read(io, String)
    end
    @test count("MYG_ESCGI", text) == 2
    @test count('\n', text) == 2 * 9
  end

  @testset "Display" begin
    problem = Alignment(["AR", "N", "WWW"])
    @test repr("text/plain", problem) == "Alignment:\n|AR\n|N\n|WWW"
    @test shown(problem, pack([1, 0, 3])) == "A|R\n|N\nWWW|"
    # nothing to align
    empty = Alignment(["", ""])
    @test moves(empty, solve(empty).path) == []
  end
end
