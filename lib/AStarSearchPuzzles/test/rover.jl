@testset "Rover" begin
  using AStarSearchPuzzles.RoverPuzzle: Disk, FIELD, Field
  using AStarSearchPuzzles.RoverPuzzle:
    curve, depth, distance, positions, slowness, traveltime, waypoints
  # other puzzles have constants with the same names
  (; START, GOAL) = AStarSearchPuzzles.RoverPuzzle
  empty = Field(20, 12, [], [])

  @testset "Travel time" begin
    @test traveltime(empty, (1.0, 1.0), (4.0, 5.0)) ≈ 5
    @test traveltime(empty, [(0.0, 0.0), (3.0, 4.0), (3.0, 5.0)]) ≈ 6
    sandy = Field(20, 12, [], [Disk((5.0, 5.0), 1.0)])
    @test slowness(sandy, (5.0, 5.0)) == 4
    @test slowness(sandy, (15.0, 5.0)) ≈ 1
    # the integral of the slowness along a line that goes through the center
    @test traveltime(sandy, (0.0, 5.0), (10.0, 5.0)) ≈ 10 + 3sqrt(pi) rtol = 1e-3
  end

  @testset "Rocks" begin
    rock = Disk((5.0, 5.0), 2.0)
    @test depth(rock, (0.0, 5.0), (10.0, 5.0)) == 2
    @test depth(rock, (0.0, 6.0), (10.0, 6.0)) ≈ 1
    @test depth(rock, (0.0, 7.5), (10.0, 7.5)) == 0
    # it ends before the rock
    @test depth(rock, (0.0, 5.0), (2.5, 5.0)) == 0
    # a move that doesn't go anywhere
    @test depth(rock, (5.0, 4.0), (5.0, 4.0)) ≈ 1
  end

  @testset "Path on the grid" begin
    puzzle = Rover()
    result = solve(puzzle)
    path = positions(puzzle, result.path)
    @test result.status == :success
    @test (path[1], path[end]) == (START, GOAL)
    @test result.cost ≈ traveltime(FIELD, path)
    @test all(i -> depth(FIELD, path[i], path[i + 1]) == 0, 1:(length(path) - 1))
    # the same cost without the heuristic
    @test solve(puzzle; heuristic = defaultheuristic).cost ≈ result.cost
    # 20 diagonal moves and 16 straight ones
    straight = Rover(empty)
    result = solve(straight)
    @test result.cost ≈ 0.5 * (20sqrt(2) + 16)
    directions = moves(straight, result.path)
    @test (count(==("NE"), directions), count(==("E"), directions)) == (20, 16)
    # a finer grid has more paths
    @test solve(Rover(; step = 0.25)).cost < solve(puzzle).cost
    # a wall from side to side
    wall = Field(20, 12, [Disk((10.0, y), 1.0) for y = 0.0:12.0], [])
    @test solve(Rover(wall)).status == :nopath
  end

  @testset "Directions" begin
    (; directions) = AStarSearchPuzzles.RoverPuzzle
    @test length.(directions.(1:5)) == [8, 16, 32, 48, 80]
    # more directions, shorter paths on the same grid
    costs = [solve(Rover(; reach)).cost for reach = 1:3]
    @test issorted(costs; rev = true) && allunique(costs)
    path = [(0, 0), (1, 2), (0, 2), (3, 0)]
    @test moves(Rover(; reach = 3), path) == ["NNE", "W", "SSEEE"]
    @test_throws ArgumentError Rover(; reach = 0)
  end

  @testset "Launches" begin
    (; corridor) = AStarSearchPuzzles.RoverPuzzle
    # 2 m around a point, without its border
    around = corridor([(5.0, 5.0)], 1, 2)
    @test around == Set((x, y) for x = 4:6 for y = 4:6)
    line = [(2.0, 2.0), (6.0, 2.0)]
    @test corridor(line, 0.5, 0.6) == Set(
      cell for
      cell in Iterators.product(0:20, 0:20) if depth(Disk(0.5 .* cell, 0.6), line...) > 0
    )

    first = Rover()
    coarse = solve(first)
    puzzle, result = first, coarse
    for reach in (3, 4, 5, 5)
      last = result.cost
      puzzle = Rover(puzzle, result.path; reach)
      result = solve(puzzle)
      @test result.cost < last
    end
    path = positions(puzzle, result.path)
    @test (path[1], path[end]) == (START, GOAL)
    @test all(i -> depth(FIELD, path[i], path[i + 1]) == 0, 1:(length(path) - 1))
    # better than the whole grid with 8 directions, with fewer states
    grid = solve(Rover(; step = 1 / 16))
    @test result.cost < 0.96grid.cost
    @test result.closedsetsize < grid.closedsetsize / 2

    # a corridor as large as the field is the whole grid
    @test solve(Rover(first, coarse.path; width = 30)).cost ==
          solve(Rover(; step = 0.25)).cost
    @test_throws ArgumentError Rover(first, coarse.path; step = 0)
    @test_throws ArgumentError Rover(first, coarse.path; width = 0.1)
  end

  @testset "Puzzle" begin
    @test_throws ArgumentError Rover(; step = 0)
    @test_throws ArgumentError Rover(empty, (-1, 0))
    @test_throws ArgumentError Rover(empty, (1, 1), (1, 13))
    @test_throws ArgumentError Rover(FIELD, (5, 0))
    @test_throws ArgumentError Rover(FIELD, (1, 1), (5, 0))
    path = [(1, 1), (1, 2), (2, 2), (1, 1), (1, 0), (0, 0), (0, 1), (1, 0), (0, 1)]
    @test moves(Rover(), path) == ["N", "E", "SW", "S", "W", "N", "SE", "NW"]
    field = Field(4, 2, [Disk((2.0, 0.0), 0.5)], [Disk((2.0, 2.0), 0.5)])
    puzzle = Rover(field, (0, 0), (4, 1); step = 1)
    @test repr("text/plain", puzzle) == "Rover:\n..~..\n....X\n@.#.."
    @test shown(puzzle, (4, 1)) == "..~..\n....@\n..#.."
  end

  @testset "Smooth path" begin
    near(a, b) = distance(a, b) < 1e-12
    corner = [(0.0, 0.0), (4.0, 0.0), (4.0, 4.0)]
    @test all(near.(waypoints(corner, 3), [(2.0, 0.0), (4.0, 0.0), (4.0, 2.0)]))
    smooth = curve(corner; pieces = 10)
    @test length(smooth) == 21
    # it goes through all the points
    @test all(near.(smooth[1:10:21], corner))
    # a line stays a line
    line = [(0.0, 0.0), (1.0, 2.0), (2.0, 4.0)]
    @test all(((x, y),) -> isapprox(y, 2x; atol = 1e-12), curve(line))
  end
end
