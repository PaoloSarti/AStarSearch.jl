@testset "24 puzzle" begin
  using AStarSearchPuzzles.TwentyFourPuzzle: ADJACENT, adjacentcells
  using AStarSearchPuzzles.TwentyFourPuzzle: ALLCELLS, CELLS, GOAL, GROUPS, TileHeuristic
  using AStarSearchPuzzles.TwentyFourPuzzle:
    expandregion, makepattern, maxregions, mirroredtile, nextboards
  (; pack, tile, unpack) = AStarSearchPuzzles.TwentyFourPuzzle

  # smaller groups than the default ones, to make the databases in a short time
  groups = (
    (1, 2, 6, 7),
    (3, 4, 5, 10),
    (8, 9, 13, 14),
    (11, 12, 16, 17),
    (15, 19, 20, 24),
    (18, 21, 22, 23),
  )
  heuristic = TileHeuristic(groups)

  @testset "Moves" begin
    table = [
      1 2 3 4 5
      6 7 8 9 10
      11 12 0 13 14
      16 17 18 19 15
      21 22 23 24 20
    ]
    board = pack(table)
    @test unpack(board) == table
    @test unpack(GOAL) == permutedims(reshape([1:24; 0], 5, 5))
    function moved(row, col)
      t = copy(table)
      t[3, 3], t[row, col] = t[row, col], t[3, 3]
      return t
    end
    @test Set(unpack.(nextboards(board))) ==
          Set([moved(2, 3), moved(4, 3), moved(3, 2), moved(3, 4)])
    @test length(nextboards(GOAL)) == 2
    # the table is filled when the package is compiled
    @test adjacentcells.(0:(CELLS - 1)) == ADJACENT
    @test (adjacentcells(0), adjacentcells(12)) == ([5, 1], [7, 17, 11, 13])
  end

  @testset "Every group has different tiles" begin
    for g in (GROUPS, groups)
      @test sort(collect(Iterators.flatten(g))) == 1:24
    end
  end

  @testset "Regions of free cells" begin
    # the first cell is cut off by the tiles in the cells next to it
    cells = (1, 5)
    @test makepattern(cells, 0).region == 1
    @test count_ones(makepattern(cells, 24).region) == 22
    @test makepattern((7, 8), 24).region == ALLCELLS & ~UInt32(1 << 7 | 1 << 8)
    # the most regions, among all the ways to choose the cells
    function regions(n)
      most = 0
      for set = UInt32(0):ALLCELLS
        count_ones(set) == n || continue
        free = ALLCELLS & ~set
        found = 0
        while free != 0
          free &= ~expandregion(free & -free, free)
          found += 1
        end
        most = max(most, found)
      end
      return most
    end
    @test all(regions(n) <= maxregions(n) for n = 1:6)
  end

  @testset "The heuristic is optimistic" begin
    # breadth first search from the goal: the depth is the exact number of moves
    seen = Set([GOAL])
    layer = [GOAL]
    @test heuristic(GOAL, GOAL) == 0
    optimistic = true
    for depth = 1:14
      next = empty(layer)
      for board in layer, neighbour in nextboards(board)
        neighbour in seen && continue
        push!(seen, neighbour)
        push!(next, neighbour)
        optimistic &= heuristic(neighbour, GOAL) <= depth
      end
      layer = next
    end
    @test optimistic
    @test length(seen) > 10_000
  end

  @testset "The heuristic is consistent and at least as strong as the distances" begin
    distances(board) = sum(0:(CELLS - 1)) do cell
      t = tile(board, cell)
      return t == 0 ? 0 : sum(abs.(divrem(cell, 5) .- divrem(t - 1, 5)))
    end
    # swap rows and columns, and the tiles accordingly
    mirrored(board) =
      pack(permutedims(map(t -> t == 0 ? 0 : mirroredtile(t), unpack(board))))
    rng = MersenneTwister(1)
    consistent = stronger = symmetric = true
    for _ = 1:5_000
      board = pack(reshape(shuffle(rng, 0:24), 5, 5))
      estimate = heuristic(board, GOAL)
      stronger &= estimate >= distances(board)
      symmetric &= estimate == heuristic(mirrored(board), GOAL)
      consistent &=
        all(abs(estimate - heuristic(next, GOAL)) <= 1 for next in nextboards(board))
    end
    @test consistent
    @test stronger
    @test symmetric
    @inferred heuristic(GOAL, GOAL)
  end

  @testset "Random boards" begin
    @test Puzzle24(0).board == GOAL
    @test Puzzle24(1).board in nextboards(GOAL)
    # an even number of moves, and the last one is never undone
    @test Puzzle24(2).board != GOAL
    @test Puzzle24(50; rng = MersenneTwister(1)) == Puzzle24(50; rng = MersenneTwister(1))
    # the ones shuffled with moves can always be solved, and swapping two tiles never
    rng = MersenneTwister(1)
    for shuffles in [0:20; 1000:1020]
      board = Puzzle24(shuffles; rng).board
      table = unpack(board)
      @test Puzzle24(table).board == board
      a, b = findall(!=(0), table)[1:2]
      table[a], table[b] = table[b], table[a]
      @test_throws ArgumentError Puzzle24(table)
    end
    @test_throws ArgumentError Puzzle24(zeros(Int, 5, 5))
    @test_throws ArgumentError Puzzle24([1 2 3; 4 5 6; 7 8 0])
  end

  @testset "Best paths" begin
    # best costs also found with larger groups
    # fixed boards, because the random numbers change with the version of Julia
    boards = [
      46 => [
        11 6 12 3 9
        16 1 2 14 4
        0 7 8 10 5
        21 17 13 20 18
        22 23 24 19 15
      ],
      48 => [
        1 3 5 10 15
        6 8 4 0 9
        7 18 11 13 20
        17 2 21 14 19
        16 12 22 23 24
      ],
      56 => [
        0 6 3 14 9
        11 1 12 10 4
        16 21 8 2 5
        22 7 13 20 18
        23 17 24 19 15
      ],
    ]
    for (cost, table) in boards,
      (search, kwargs) in (
        (astar, (;)),
        (idastar, (;)),
        (memory_bounded_astar, (; maxstates = 10_000)),
        (anytime_astar, (;)),
      )

      puzzle = Puzzle24(table)
      res = solve(puzzle, search; heuristic, kwargs...)
      @test res.status == :success
      @test res.cost == cost

      # play the moves on the table
      table = copy(table)
      for tile in moves(puzzle, res.path)
        from, to = findfirst(==(tile), table), findfirst(==(0), table)
        @test sum(abs, Tuple(from - to)) == 1
        table[from], table[to] = 0, tile
      end
      @test table == unpack(GOAL)
    end

    # the default databases take several minutes while the coverage is measured, so use these ones
    AStarSearchPuzzles.TwentyFourPuzzle.DEFAULTHEURISTIC.value[] = heuristic
    cost, table = boards[1]
    @test solve(Puzzle24(table)).cost == cost
  end

  @testset "Display" begin
    puzzle = Puzzle24(0)
    text = "  1  2  3  4  5\n  6  7  8  9 10\n 11 12 13 14 15\n 16 17 18 19 20\n 21 22 23 24   "
    @test repr("text/plain", puzzle) == "Puzzle24:\n" * text
    @test shown(puzzle, GOAL) == text
  end
end
