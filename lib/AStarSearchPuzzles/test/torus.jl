@testset "Torus puzzle" begin
  using AStarSearchPuzzles.TorusPuzzle:
    COLS, GOAL_STATE, ROWS, TABLES, down, groupings, left, nextstates, patterntable
  using AStarSearchPuzzles.TorusPuzzle: right, torusheuristic, up
  # other puzzles have functions with the same names
  pack, unpack = AStarSearchPuzzles.TorusPuzzle.pack, AStarSearchPuzzles.TorusPuzzle.unpack

  @testset "Moves" begin
    grid = [
      7 2 16 4
      5 11 1 8
      9 10 6 12
      13 3 15 14
    ]
    board = pack(grid)
    describe(next) = only(moves(Torus(grid), [board, next]))
    @test unpack(board) == grid
    @test unpack(GOAL_STATE) == [COLS * (r - 1) + c for r = 1:ROWS, c = 1:COLS]
    # the same moves on the matrix
    function shifted(i, j, step)
      g = copy(grid)
      g[i, j] = circshift(g[i, j], step)
      return g
    end
    for i = 1:ROWS
      @test unpack(left(board, i)) == shifted(i, :, -1)
      @test unpack(right(board, i)) == shifted(i, :, 1)
      @test describe(left(board, i)) == "row $i left"
      @test describe(right(board, i)) == "row $i right"
    end
    for j = 1:COLS
      @test unpack(up(board, j)) == shifted(:, j, -1)
      @test unpack(down(board, j)) == shifted(:, j, 1)
      @test describe(up(board, j)) == "column $j up"
      @test describe(down(board, j)) == "column $j down"
    end
    @test length(unique(nextstates(board))) == 2 * (ROWS + COLS)
  end

  @testset "The heuristic is optimistic" begin
    # breadth first search from the goal: the depth is the exact number of moves
    seen = Set([GOAL_STATE])
    layer = [GOAL_STATE]
    @test torusheuristic(GOAL_STATE, GOAL_STATE) == 0
    optimistic = true
    for depth = 1:4
      next = empty(layer)
      for board in layer, neighbour in nextstates(board)
        neighbour in seen && continue
        push!(seen, neighbour)
        push!(next, neighbour)
        optimistic &= torusheuristic(neighbour, GOAL_STATE) <= depth
      end
      layer = next
    end
    @test optimistic
    @test length(seen) > 20_000
  end

  @testset "The heuristic is consistent and at least as strong as the distances" begin
    # moves needed to cover the distances of all the tiles, one direction at a time
    function distances(board)
      horizontal = vertical = 0
      for r = 1:ROWS, c = 1:COLS
        goalrow, goalcol = fldmod1(unpack(board)[r, c], COLS)
        vertical += min(mod(r - goalrow, ROWS), mod(goalrow - r, ROWS))
        horizontal += min(mod(c - goalcol, COLS), mod(goalcol - c, COLS))
      end
      return cld(horizontal + vertical, COLS)
    end
    rng = MersenneTwister(1)
    consistent = true
    stronger = true
    for _ = 1:5_000
      board = pack(reshape(shuffle(rng, 1:(ROWS * COLS)), ROWS, COLS))
      estimate = torusheuristic(board, GOAL_STATE)
      stronger &= estimate >= distances(board)
      consistent &= all(
        abs(estimate - torusheuristic(neighbour, GOAL_STATE)) <= 1 for
        neighbour in nextstates(board)
      )
    end
    @test consistent
    @test stronger
  end

  @testset "The tables are the costs of each group" begin
    # the tables are filled when the package is compiled
    @test length(groupings()) == length(TABLES)
    for (groups, tables) in zip(groupings(), TABLES), (tiles, table) in tables
      @test tiles in groups
      @test patterntable(tiles).costs == table.costs
    end
  end

  @testset "Already at goal" begin
    res = solve(Torus(0))
    @test (res.status, res.cost, length(res.path)) == (:success, 0, 1)
  end

  @testset "Row 1 shifted by 2" begin
    puzzle = Torus([
      3 4 1 2
      5 6 7 8
      9 10 11 12
      13 14 15 16
    ])
    res = solve(puzzle)
    @test (res.status, res.cost) == (:success, 2)
    @test moves(puzzle, res.path) in (fill("row 1 left", 2), fill("row 1 right", 2))
  end

  @testset "Best paths" begin
    # best costs also found with the distances of the tiles as heuristic. The grids are fixed, because
    # the random numbers change with the version of Julia
    grids = [
      8 => [15 7 3 4; 1 14 8 5; 16 11 12 10; 2 9 6 13],
      10 => [5 10 8 13; 4 15 7 11; 14 2 16 9; 3 12 1 6],
      12 => [12 10 8 14; 5 3 16 11; 2 6 13 4; 1 9 15 7],
    ]
    for (cost, grid) in grids, search in (astar, idastar, anytime_astar)
      res = solve(Torus(grid), search)
      @test res.status == :success
      @test res.cost == cost
      @test length(res.path) == cost + 1
      @test all(b in nextstates(a) for (a, b) in zip(res.path, res.path[2:end]))
    end
  end

  @testset "Puzzle" begin
    @test Torus(1).board in nextstates(GOAL_STATE)
    @test Torus(9; rng = MersenneTwister(1)) == Torus(9; rng = MersenneTwister(1))
    @test_throws ArgumentError Torus(ones(Int, 4, 4))
    @test_throws ArgumentError Torus([1 2; 3 4])
    @test repr("text/plain", Torus(0)) ==
          "Torus:\n  1  2  3  4\n  5  6  7  8\n  9 10 11 12\n 13 14 15 16"
  end
end
