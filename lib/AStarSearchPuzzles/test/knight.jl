@testset "Knight moves" begin
  using AStarSearchPuzzles.KnightPuzzle: knightheuristic, knightmoves

  @testset "Moves" begin
    squares = knightmoves((3, -4))
    @test allunique(squares)
    @test length(squares) == 8
    @test all(sort([abs(x - 3), abs(y + 4)]) == [1, 2] for (x, y) in squares)
  end

  @testset "The heuristic is optimistic and consistent" begin
    # the exact distances from the centre, with a breadth first search on a large enough part
    exact = Dict((0, 0) => 0)
    queue = [(0, 0)]
    for square in queue # it grows during the loop
      for next in knightmoves(square)
        if maximum(abs, next) <= 20 && !haskey(exact, next)
          exact[next] = exact[square] + 1
          push!(queue, next)
        end
      end
    end
    @test length(exact) == 41^2
    @test all(knightheuristic(square, (0, 0)) <= moves for (square, moves) in exact)
    @test all(
      knightheuristic(square, (0, 0)) <= 1 + knightheuristic(next, (0, 0)) for
      square in keys(exact) for next in knightmoves(square)
    )
    # and the searches find them
    for square in ((1, 0), (1, 1), (2, 2), (-3, 5), (10, -7))
      @test solve(Knight((0, 0), square)).cost == exact[square]
    end
  end

  @testset "Best paths" begin
    puzzle = Knight((0, 0), (20, 13))
    for search in (astar, idastar, anytime_astar, bidirectional_astar, breadthfirst)
      res = solve(puzzle, search)
      @test (res.status, res.cost) == (:success, 11)
      @test (first(res.path), last(res.path)) == ((0, 0), (20, 13))
      @test all(b in knightmoves(a) for (a, b) in zip(res.path, res.path[2:end]))
      steps = moves(puzzle, res.path)
      @test length(steps) == 11
      @test reduce((a, b) -> a .+ b, steps) == (20, 13)
    end
    # already there
    res = solve(Knight((5, 5), (5, 5)))
    @test (res.status, res.cost, res.path) == (:success, 0, [(5, 5)])
  end

  @testset "Puzzle" begin
    puzzle = Knight((0, 0), (3, 1))
    @test moves(puzzle, [(0, 0), (1, 2), (3, 1)]) == [(1, 2), (2, -1)]
    @test repr("text/plain", puzzle) == "Knight:\n...X\n@..."
    # the board grows if the knight is out of it
    @test shown(puzzle, (1, 2)) == ".@..\n...X\n...."
    @test shown(puzzle, (-1, -2)) == "....X\n.....\n.....\n@...."
    @test shown(puzzle, (3, 1)) == "...@\n...."
    # too large to be drawn
    @test shown(Knight((0, 0), (99, 0)), (0, 0)) == "@" * "."^98 * "X"
    @test shown(Knight((0, 0), (100, 0)), (0, 0)) == "(0, 0)"
    @test shown(Knight((0, 0), (0, -100)), (1, 2)) == "(1, 2)"
  end
end
