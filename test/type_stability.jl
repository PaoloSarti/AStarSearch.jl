@testset "Type stability" begin
  # shortest paths on a 5x5 grid
  function grid_neighbours((x, y))
    candidates = [(x + 1, y), (x, y + 1), (x - 1, y), (x, y - 1)]
    return filter(p -> all(in(1:5), p), candidates)
  end
  manhattan(a, b) = abs(a[1] - b[1]) + abs(a[2] - b[2])
  euclidean(a, b) = hypot(a[1] - b[1], a[2] - b[2])
  floatcost(a, b) = 1.5

  start = (1, 1)
  goal = (5, 5)
  State = Tuple{Int, Int}

  @testset "$search" for search in (astar, parallel_astar)
    res = @inferred search(grid_neighbours, start, goal)
    @test res isa AStarResult{State, Int64}
    @test res.cost == 8

    res = @inferred search(grid_neighbours, start, goal; heuristic = manhattan)
    @test res.cost == 8

    res = @inferred search(
      grid_neighbours,
      start,
      goal;
      heuristic = euclidean,
      cost = floatcost,
      key = string,
      timeout = 60,
      maxcost = 100,
      upperbound = 100,
      reopen_closedset = true,
    )
    @test res isa AStarResult{State, Float64}
    @test res.cost == 12.0

    # a floating point heuristic is enough to have a floating point cost
    res = @inferred search(grid_neighbours, start, goal; heuristic = euclidean)
    @test res isa AStarResult{State, Float64}
    @test res.cost == 8.0
  end

  @testset "astar with a cost wider than the heuristic" begin
    # the cost type is only known after the first expansion, so it can be one of the two
    Result = Union{AStarResult{State, Int64}, AStarResult{State, Float64}}
    res = @inferred Result astar(grid_neighbours, start, goal; cost = floatcost)
    @test res isa AStarResult{State, Float64}
    @test res.cost == 12.0
  end

  @testset "$search" for search in (idastar, parallel_idastar)
    res = @inferred search(grid_neighbours, start, goal; heuristic = manhattan)
    @test res isa AStarResult{State, Int64}
    @test res.cost == 8

    res = @inferred search(
      grid_neighbours,
      start,
      goal;
      heuristic = euclidean,
      cost = floatcost,
      key = string,
      timeout = 60,
      maxcost = 100,
      upperbound = 100,
      tablesize = 100,
    )
    @test res isa AStarResult{State, Float64}
    @test res.cost == 12.0
  end

  @testset "memory_bounded_astar" begin
    for maxstates in (5, 10^6)
      res = @inferred memory_bounded_astar(
        grid_neighbours,
        start,
        goal;
        heuristic = manhattan,
        maxstates,
      )
      @test res isa AStarResult{State, Int64}
      @test res.cost == 8

      res = @inferred memory_bounded_astar(
        grid_neighbours,
        start,
        goal;
        heuristic = euclidean,
        cost = floatcost,
        key = string,
        timeout = 60,
        maxcost = 100,
        upperbound = 100,
        reopen_closedset = true,
        weight = 1.5,
        maxstates,
      )
      @test res isa AStarResult{State, Float64}
      @test 12 <= res.cost <= 18
    end
  end

  @testset "anytime_astar" begin
    # the bound doesn't change the type of the cost, even if it's a floating point number
    res = @inferred anytime_astar(grid_neighbours, start, goal; heuristic = manhattan)
    @test res isa AnytimeAStarResult{State, Int64}
    @test res.cost == 8

    res = @inferred anytime_astar(
      grid_neighbours,
      start,
      goal;
      heuristic = euclidean,
      cost = floatcost,
      key = string,
      timeout = 60,
      maxcost = 100,
      upperbound = 100,
      weight = 2.5,
    )
    @test res isa AnytimeAStarResult{State, Float64}
    @test res.cost == 12.0
  end

  @testset "weight" begin
    for search in (astar, parallel_astar, idastar, parallel_idastar)
      res =
        @inferred search(grid_neighbours, start, goal; heuristic = manhattan, weight = 2)
      @test res isa AStarResult{State, Int64}
      res =
        @inferred search(grid_neighbours, start, goal; heuristic = manhattan, weight = 1.5)
      @test res isa AStarResult{State, Float64}
    end
  end

  # `@inferred` only checks the type of the result. If Julia has to look for a function at runtime
  # for each state, it also allocates memory for each one
  @testset "$search doesn't allocate for each state" for search in (
    astar,
    anytime_astar,
    bidirectional_astar,
    memory_bounded_astar,
  )
    function lazy_neighbours((x, y))
      steps = ((1, 0), (0, 1), (-1, 0), (0, -1))
      return ((x + a, y + b) for (a, b) in steps if x + a in 1:200 && y + b in 1:200)
    end
    unevencost(a, b) = 1 + (7b[1] + 13b[2]) % 9
    run() =
      search(lazy_neighbours, (1, 1), (200, 200); heuristic = manhattan, cost = unevencost)
    @test run().closedsetsize > 10_000
    @test (@allocations run()) < 1000
  end

  @testset "$search" for search in (depthfirst, breadthfirst, iterative_deepening)
    res = @inferred search(grid_neighbours, start, goal)
    @test res isa AStarResult{State, Int64}
    @test res.status == :success

    # the cost of a path without moves is always an integer
    Result = Union{AStarResult{State, Int64}, AStarResult{State, Float64}}
    res = @inferred Result search(grid_neighbours, start, goal; cost = floatcost)
    @test res isa AStarResult{State, Float64}
  end
end
