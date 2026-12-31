@testset "Maze" begin
  using AStarSearchPuzzles.MazePuzzle: mazeneighbours, showpath

  walls = [
    0 0 1 0 0
    0 1 0 0 0
    0 1 0 0 1
    0 0 0 1 1
    1 0 1 0 0
  ] .== 1
  first, last = CartesianIndex(1, 1), CartesianIndex(1, 5)

  @testset "Shortest path" begin
    puzzle = Maze(walls, first, last)
    for search in (astar, idastar, bidirectional_astar, breadthfirst)
      res = solve(puzzle, search)
      @test (res.status, res.cost) == (:success, 10)
      @test res.path[1:6] ==
            CartesianIndex.([(1, 1), (2, 1), (3, 1), (4, 1), (4, 2), (4, 3)])
      @test moves(puzzle, res.path[1:7]) == ["down", "down", "down", "right", "right", "up"]
    end
    # back to the start
    @test moves(puzzle, [CartesianIndex(1, 2), first]) == ["left"]
  end

  @testset "No path" begin
    closed = copy(walls)
    closed[4, 1] = true
    @test solve(Maze(closed, first, last)).status == :nopath
  end

  @testset "Random mazes" begin
    for (rows, columns) in ((1, 1), (1, 6), (12, 7), (100, 100))
      puzzle = Maze(rows, columns; rng = MersenneTwister(1))
      @test size(puzzle.walls) == (2rows + 1, 2columns + 1)
      # one path between each pair of places: a tree has a passage less than the cells
      @test count(!, puzzle.walls) == 2rows * columns - 1
      # without a goal, all the places are visited
      res = solve(puzzle, breadthfirst; isgoal = (place, goal) -> false)
      @test res.closedsetsize == count(!, puzzle.walls)
      res = solve(puzzle)
      @test res.status == :success
      @test all(
        b in mazeneighbours(puzzle.walls, a) for (a, b) in zip(res.path, res.path[2:end])
      )
    end
    a, b = (Maze(9, 9; rng = MersenneTwister(1)) for _ = 1:2)
    @test a.walls == b.walls
    @test_throws ArgumentError Maze(0, 3)
  end

  @testset "Puzzle" begin
    @test_throws ArgumentError Maze(walls, CartesianIndex(1, 3), last)
    @test_throws ArgumentError Maze(walls, first, CartesianIndex(6, 1))
    puzzle = Maze(walls, first, last)
    @test repr("text/plain", puzzle) == "Maze:\n@ # X\n #   \n #  #\n   ##\n# #  "
    @test shown(puzzle, last) == "  # @\n #   \n #  #\n   ##\n# #  "
    printed = mktemp() do _, io
      redirect_stdout(() -> showpath(puzzle, solve(puzzle).path), io)
      seekstart(io)
      return read(io, String)
    end
    @test count('*', printed) == 11
    @test endswith(printed, "\n")
  end
end
