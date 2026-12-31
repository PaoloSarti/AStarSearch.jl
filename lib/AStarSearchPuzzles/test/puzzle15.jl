@testset "15 puzzle" begin
  using AStarSearchPuzzles: PackedBoard
  startof, goalof = AStarSearchPuzzles.start, AStarSearchPuzzles.goal

  goaltable = [
    1 2 3 4
    5 6 7 8
    9 10 11 12
    13 14 15 0
  ]
  goal = PackedBoard.pack(goaltable)
  linearconflict(board) = PackedBoard.linearconflict(board, goal)

  @testset "Linear conflict values" begin
    # `line` replaces the first row, or the first column, of the solved board
    function withrow(line)
      table = copy(goaltable)
      table[1, :] = line
      return PackedBoard.pack(table)
    end
    function withcolumn(line)
      table = copy(goaltable)
      table[:, 1] = line
      return PackedBoard.pack(table)
    end

    @test linearconflict(goal) == 0
    # distance + 2 for each tile that has to leave the line
    @test linearconflict(withrow([2, 1, 3, 4])) == 2 + 2
    @test linearconflict(withrow([3, 2, 1, 4])) == 4 + 4
    @test linearconflict(withrow([4, 1, 2, 3])) == 6 + 2
    @test linearconflict(withrow([4, 3, 2, 1])) == 8 + 6
    @test linearconflict(withcolumn([5, 1, 9, 13])) == 2 + 2
    @test linearconflict(withcolumn([13, 1, 5, 9])) == 6 + 2
    @test linearconflict(withcolumn([13, 9, 5, 1])) == 8 + 6
    # tiles in the wrong order, but not in their goal line
    @test linearconflict(PackedBoard.pack([
      6 5 3 4
      1 2 7 8
      9 10 11 12
      13 14 15 0
    ])) == 6
  end

  @testset "The tables are the costs of each line" begin
    # the tables are filled when the package is compiled
    (; ROWCOSTS, COLUMNCOSTS, linecosts, rowgoal, columngoal) = PackedBoard
    @test linecosts(rowgoal) == ROWCOSTS
    @test linecosts(columngoal) == COLUMNCOSTS
  end

  @testset "Linear conflict is optimistic" begin
    # breadth first search from the goal: the depth is the exact number of moves
    seen = Set([goal])
    layer = [goal]
    optimistic = true
    for depth = 1:18
      next = UInt64[]
      for board in layer, neighbour in PackedBoard.neighbours(board)
        neighbour in seen && continue
        push!(seen, neighbour)
        push!(next, neighbour)
        optimistic &= linearconflict(neighbour) <= depth
      end
      layer = next
    end
    @test optimistic
    @test length(seen) > 50_000
  end

  @testset "Linear conflict is consistent and at least as strong as the swaps" begin
    rng = MersenneTwister(1)
    consistent = true
    stronger = true
    for _ = 1:20_000
      board = PackedBoard.pack(reshape(shuffle(rng, 0:15), 4, 4))
      estimate = linearconflict(board)
      stronger &= estimate >= PackedBoard.heuristic(board, goal)
      consistent &= all(
        abs(estimate - linearconflict(neighbour)) <= 1 for
        neighbour in PackedBoard.neighbours(board)
      )
    end
    @test consistent
    @test stronger
  end

  @testset "Best paths with linear conflict" begin
    boards = [
      40 => [
        1 8 2 14
        5 3 12 7
        0 4 6 15
        10 9 11 13
      ],
      46 => [
        6 9 4 3
        7 0 1 10
        14 13 2 11
        12 5 8 15
      ],
    ]
    for (best, table) in boards,
      (search, kwargs) in (
        (astar, (;)),
        (idastar, (;)),
        (memory_bounded_astar, (; maxstates = 10_000)),
        (anytime_astar, (;)),
      )

      puzzle = Puzzle15(table)
      res = solve(puzzle, search; kwargs...)
      @test res.status == :success
      @test res.cost == best
      @test length(res.path) == best + 1
      @test all(b in PackedBoard.neighbours(a) for (a, b) in zip(res.path, res.path[2:end]))

      # play the moves on the table
      table = copy(table)
      for tile in moves(puzzle, res.path)
        from, to = findfirst(==(tile), table), findfirst(==(0), table)
        @test sum(abs, Tuple(from - to)) == 1
        table[from], table[to] = 0, tile
      end
      @test table == goaltable
    end
  end

  @testset "Puzzle" begin
    solved = Puzzle15(goaltable)
    @test startof(solved) == goalof(solved) == goal
    @test solve(solved).cost == 0
    @test Puzzle15(0) == solved
    @test repr("text/plain", solved) ==
          "15 puzzle:\n  1  2  3  4\n  5  6  7  8\n  9 10 11 12\n 13 14 15   "

    @test_throws ArgumentError Puzzle15(zeros(Int, 4, 4))
    @test_throws ArgumentError Puzzle15(reshape(0:8, 3, 3))
    # two tiles swapped
    @test_throws ArgumentError Puzzle15([1 2 3 4; 5 6 7 8; 9 10 11 12; 13 15 14 0])

    # the boards shuffled with moves can always be solved, and swapping two tiles never
    rng = MersenneTwister(1)
    for shuffles in [0:20; 1000:1020]
      board = startof(Puzzle15(shuffles; rng))
      table = [PackedBoard.tile(board, 4row + col) for row = 0:3, col = 0:3]
      @test startof(Puzzle15(table)) == board
      a, b = findall(!=(0), table)[1:2]
      table[a], table[b] = table[b], table[a]
      @test_throws ArgumentError Puzzle15(table)
    end
    @test Puzzle15(50; rng = MersenneTwister(2)) == Puzzle15(50; rng = MersenneTwister(2))
    @test solve(Puzzle15(5)).cost <= 5
  end
end
