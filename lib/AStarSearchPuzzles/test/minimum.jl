@testset "Minimum" begin
  using AStarSearchPuzzles.MinimumPuzzle: Sample, measure, position
  # four valleys with the same depth
  himmelblau((x, y)) = (x^2 + y - 11)^2 + (x + y^2 - 7)^2
  bowl(x) = sum(abs2, x)

  @testset "Arguments" begin
    minimum(args...; kwargs...) = Minimum(bowl, args...; target = 0.1, kwargs...)
    @test_throws ArgumentError minimum((0, 0), (1, 0))
    @test_throws ArgumentError minimum((0, 0), (1, 1); start = (2, 0))
    @test_throws ArgumentError minimum((0, 0), (1, 1); slope = 0)
    @test_throws ArgumentError minimum((0, 0), (1, 1); step = 0)
    @test_throws ArgumentError minimum((0, 0), (1, 1); levels = 0)
    @test_throws ArgumentError minimum((0, 0), (1, 1); pause = -1)
    @test_throws ArgumentError minimum((0, 0), (1, 1); detail = -1)
    @test_throws ArgumentError Minimum(bowl, (0, 0), (1, 1); target = -Inf)
    @test_throws ArgumentError Minimum(x -> NaN, (0, 0), (1, 1); target = 0)
    # 3^n - 1 or 2n directions
    @test length(minimum((-1, -1), (1, 1)).directions) == 8
    @test length(minimum((-1, -1), (1, 1); diagonals = false).directions) == 4
    @test length(minimum(ntuple(_ -> -1, 5), ntuple(_ -> 1, 5)).directions) == 10
    @test length(minimum(ntuple(_ -> -1, 30), ntuple(_ -> 1, 30)).directions) == 60
  end

  @testset "Unknown slope" begin
    calls = Ref(0)
    counted(x) = (calls[] += 1; himmelblau(x))
    puzzle = Minimum(counted, (-5, -5), (5, 5); target = 0.1)
    result = solve(puzzle)
    @test result.status == :success
    @test himmelblau(position(puzzle, result.path[end])) <= 0.1
    # no point is measured twice, not even by another search
    @test calls[] == length(puzzle.values) < 500
    @test solve(puzzle).cost == result.cost
    @test calls[] == length(puzzle.values)
    # the cost is the distance plus the pauses
    steps = moves(puzzle, result.path)
    @test reduce((a, b) -> a .+ b, steps) == position(puzzle, result.path[end])
    @test result.cost ≈ sum(step -> hypot(step...) + puzzle.pause, steps)

    five = ntuple(_ -> 5, 5)
    start = (3.3, -2.7, 1.1, -4, 2.2)
    @test solve(Minimum(bowl, .-five, five; target = 0.1, start)).status == :success
  end

  @testset "Cheapest path" begin
    # the slope of the distance from a point is 1
    f(x) = min(hypot((x .- (3.1, 2.2))...), 0.5 + hypot((x .- (-1.0, 0.5))...))
    make(slope) = Minimum(f, (-4, -4), (4, 4); target = 0.2, slope, levels = 4)
    best = solve(make(1); heuristic = defaultheuristic)
    puzzle = make(1)
    result = solve(puzzle)
    @test result.cost ≈ best.cost
    @test result.closedsetsize < best.closedsetsize
    # the heuristic is optimistic and consistent along the path
    h = AStarSearchPuzzles.heuristic(puzzle)
    (; cost) = AStarSearchPuzzles.options(puzzle)
    @test all(
      h(a, 0.2) <= cost(a, b) + h(b, 0.2) for (a, b) in zip(result.path, result.path[2:end])
    )
    @test solve(make(1 / 3)).cost <= 3best.cost + 1e-9
    for algorithm in (memory_bounded_astar, parallel_astar)
      @test solve(make(1), algorithm).cost ≈ best.cost
    end
  end

  @testset "Greedy" begin
    puzzle = Minimum(himmelblau, (-5, -5), (5, 5); target = 0.1, travel = false)
    result = solve(puzzle)
    @test result.status == :success
    @test result.cost == 0
    @test measure(puzzle, result.path[end]) <= 0.1
    # only the order of the values matters
    scaled = Minimum(x -> 7himmelblau(x), (-5, -5), (5, 5); target = 0.7, travel = false)
    @test solve(scaled).path == result.path

    # the same value is worse with more detail, unless it has no price
    h = AStarSearchPuzzles.heuristic(puzzle)
    levels = [h(Sample((32, 0), level), 0.1) for level = 1:6]
    @test issorted(levels) && allunique(levels)
    free = Minimum(himmelblau, (-5, -5), (5, 5); target = 0.1, travel = false, detail = 0)
    h = AStarSearchPuzzles.heuristic(free)
    @test h(Sample((32, 0), 1), 0.1) == h(Sample((32, 0), 6), 0.1)
    @test solve(free).status == :success

    # many valleys: without the price of the detail it is stuck in one of them
    rastrigin(x) = sum(t -> t^2 - 10cospi(2t) + 10, x)
    start = (3.3, -2.7, 1.1, -4)
    valleys(detail) = Minimum(
      rastrigin,
      (-5.12, -5.12, -5.12, -5.12),
      (5.12, 5.12, 5.12, 5.12);
      target = 2,
      start,
      detail,
      travel = false,
      evaluations = 20_000,
    )
    @test solve(valleys(0)).status == :nopath
    @test solve(valleys(0.3)).status == :success
  end

  @testset "Limits" begin
    # a target that can't be reached: the path goes to the lowest point
    puzzle = Minimum(himmelblau, (-5, -5), (5, 5); target = -1, evaluations = 300)
    result = solve(puzzle)
    @test result.status == :nopath
    @test length(puzzle.values) == 300
    @test measure(puzzle, result.path[end]) == minimum(values(puzzle.values))
    # a wall where the function has no value
    wall(x) = 1 < x[1] < 3 ? NaN : bowl(x .- (3.5, 0))
    blocked = Minimum(wall, (-4, -4), (4, 4); target = 0.1, levels = 3)
    @test solve(blocked).status == :nopath
    @test solve(blocked; heuristic = defaultheuristic).status == :nopath
  end

  @testset "Puzzle" begin
    puzzle = Minimum(bowl, (0, 0), (4, 4); target = 0, step = 1, levels = 2)
    @test repr("text/plain", puzzle) == "Minimum:\nf(2.0, 2.0) = 8.0"
    @test shown(puzzle, Sample((-1, 2), 2)) == "f(1.5, 3.0) = 11.25"
    @test moves(puzzle, [Sample((0, 0), 1), Sample((-1, 2), 2)]) == [(-0.5, 1.0)]
    # the target is already reached
    @test solve(Minimum(bowl, (-1, -1), (1, 1); target = 1)).cost == 0
  end
end
