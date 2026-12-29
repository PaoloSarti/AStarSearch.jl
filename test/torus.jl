# The example of the documentation. Its main part doesn't run when it's included.
module TorusExample
include(joinpath(dirname(@__DIR__), "examples", "torus.jl"))
end

@testset "Torus Puzzle" begin
  using .TorusExample:
    COLS, GOAL_STATE, ROWS, describe_move, down, left, nextstates, pack, random_torus, right
  using .TorusExample: unpack, up
  torus_heuristic = TorusExample.heuristic

  @testset "Moves" begin
    grid = [
      7 2 16 4
      5 11 1 8
      9 10 6 12
      13 3 15 14
    ]
    board = pack(grid)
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
      @test describe_move(board, left(board, i)) == "Shift row $i LEFT"
      @test describe_move(board, right(board, i)) == "Shift row $i RIGHT"
    end
    for j = 1:COLS
      @test unpack(up(board, j)) == shifted(:, j, -1)
      @test unpack(down(board, j)) == shifted(:, j, 1)
      @test describe_move(board, up(board, j)) == "Shift col $j UP"
      @test describe_move(board, down(board, j)) == "Shift col $j DOWN"
    end
    @test length(unique(nextstates(board))) == 2 * (ROWS + COLS)
  end

  @testset "The heuristic is optimistic" begin
    # breadth first search from the goal: the depth is the exact number of moves
    seen = Set([GOAL_STATE])
    layer = [GOAL_STATE]
    @test torus_heuristic(GOAL_STATE, GOAL_STATE) == 0
    optimistic = true
    for depth = 1:4
      next = empty(layer)
      for board in layer, neighbour in nextstates(board)
        neighbour in seen && continue
        push!(seen, neighbour)
        push!(next, neighbour)
        optimistic &= torus_heuristic(neighbour, GOAL_STATE) <= depth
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
      estimate = torus_heuristic(board, GOAL_STATE)
      stronger &= estimate >= distances(board)
      consistent &= all(
        abs(estimate - torus_heuristic(neighbour, GOAL_STATE)) <= 1 for
        neighbour in nextstates(board)
      )
    end
    @test consistent
    @test stronger
  end

  @testset "Already at goal" begin
    res = astar(nextstates, GOAL_STATE, GOAL_STATE; heuristic = torus_heuristic)
    @test res.status == :success
    @test res.cost == 0
    @test length(res.path) == 1
  end

  @testset "2-move example (row 1 shifted right ×2)" begin
    example = pack([
      3 4 1 2
      5 6 7 8
      9 10 11 12
      13 14 15 16
    ])
    res = astar(nextstates, example, GOAL_STATE; heuristic = torus_heuristic)
    @test res.status == :success
    @test res.cost == 2
  end

  @testset "Best paths of scrambled grids" begin
    # best costs also found with the distances of the tiles as heuristic
    for (moves, seed, cost) in ((10, 42, 8), (14, 1, 10), (20, 5, 12)),
      search in (astar, idastar, anytime_astar)

      start = random_torus(moves; seed)
      res = search(nextstates, start, GOAL_STATE; heuristic = torus_heuristic)
      @test res.status == :success
      @test res.cost == cost
      @test length(res.path) == cost + 1
      @test all(b in nextstates(a) for (a, b) in zip(res.path, res.path[2:end]))
    end
  end
end
