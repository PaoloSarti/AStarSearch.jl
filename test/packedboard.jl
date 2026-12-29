# The compact 15 puzzle board of the benchmarks and of the documentation
include(joinpath(ROOT, "benchmark", "packedboard.jl"))

@testset "15 Puzzle on a packed board" begin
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
    bounded(args...; kwargs...) =
      memory_bounded_astar(args...; maxstates = 10_000, kwargs...)
    for (moves, table) in boards, search in (astar, idastar, bounded, anytime_astar)
      start = PackedBoard.pack(table)
      heuristic = PackedBoard.linearconflict
      res = search(PackedBoard.neighbours, start, goal; heuristic)
      @test res.status == :success
      @test res.cost == moves
      @test length(res.path) == moves + 1
      @test all(b in PackedBoard.neighbours(a) for (a, b) in zip(res.path, res.path[2:end]))
    end
  end
end
