# The example of the documentation. Its second part, `smoothing.jl`, isn't tested here because it needs
# other packages.
module RoverExample
include(joinpath(dirname(@__DIR__), "examples", "rover.jl"))
end

@testset "Rover" begin
  using .RoverExample: Disk, FIELD, Field
  using .RoverExample: curve, depth, distance, gridpath, slowness, traveltime, waypoints

  # other examples have constants with the same names
  start, goal = RoverExample.START, RoverExample.GOAL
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
    explored = Ref(0)
    result, path = gridpath(FIELD, start, goal; visit = _ -> explored[] += 1)
    @test result.status == :success
    @test explored[] == result.closedsetsize
    @test (path[1], path[end]) == (start, goal)
    @test result.cost ≈ traveltime(FIELD, path)
    @test all(i -> depth(FIELD, path[i], path[i + 1]) == 0, 1:(length(path) - 1))
    # the same cost without the heuristic
    dijkstra = astar(
      cell -> RoverExample.gridneighbours(FIELD, 0.5, cell),
      (2, 2),
      (38, 22);
      cost = (a, b) -> traveltime(FIELD, 0.5 .* a, 0.5 .* b),
    )
    @test dijkstra.cost ≈ result.cost
    # 20 diagonal moves and 16 straight ones
    @test gridpath(empty, start, goal)[1].cost ≈ 0.5 * (20sqrt(2) + 16)
    # a finer grid has more paths
    @test gridpath(FIELD, start, goal; step = 0.25)[1].cost < result.cost
    # a wall from side to side
    wall = Field(20, 12, [Disk((10.0, y), 1.0) for y = 0.0:12.0], [])
    @test gridpath(wall, start, goal)[1].status == :nopath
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
