@testset "collatz" begin

  # A little puzzle inspired by the collatz conjecture, reach one by using the collatz conjecture moves (3n + 1 can be used even if the number is even)
  neighbours(n) = n % 2 == 0 ? [n ÷ 2, 3n + 1] : [3n + 1]

  # The best case is if the number is a power of 2, then the moves are just the log2, otherwise this is a very optimistic heuristic (it doesn't overestimate)
  heuristic(n, goal) = floor(Int64, log2(n))

  @testset "12" begin
    start = 12
    res = astar(neighbours, start, 1; heuristic)
    @test res.status == :success
    @test res.path == [12, 6, 3, 10, 5, 16, 8, 4, 2, 1]
    @test res.cost == 9
  end

  @testset "12 with maxcost" begin
    start = 12
    res = astar(neighbours, start, 1; heuristic, maxcost = 3)
    @test res.status == :nopath
    @test res.path == [12, 6, 3]
    @test res.cost == 2
  end

  @testset "12 with cost function" begin
    start = 12

    # dividing costs 1, multiplying costs 4
    cost(state, neighbour) = state / neighbour == 2 ? 1 : 4

    res = astar(neighbours, start, 1; heuristic, cost)
    @test res.status == :success
    @test res.path == [12, 6, 3, 10, 5, 16, 8, 4, 2, 1]
    @test res.cost == 15
  end

  @testset "all uninformed algorithms maxdepth" begin
    start = 12

    for algorithm in [depthfirst, breadthfirst, iterative_deepening]
      res = algorithm(neighbours, start, 1; maxdepth = 0)
      @test res.status == :nopath
      @test res.path == [start]
    end
  end

  allalgorithms = [
    astar,
    idastar,
    parallel_idastar,
    memory_bounded_astar,
    anytime_astar,
    depthfirst,
    breadthfirst,
    iterative_deepening,
  ]

  # the numbers that have `n` as a neighbour. The moves can't be undone
  predecessors(n) = n % 3 == 1 && n > 1 ? [2n, n ÷ 3] : [2n]
  bidirectional(args...; kwargs...) = bidirectional_astar(args...; predecessors, kwargs...)
  # the limit is reached immediately
  bounded(args...; kwargs...) = memory_bounded_astar(args...; maxstates = 2, kwargs...)
  push!(allalgorithms, bidirectional, bounded)

  @testset "all algorithms timeout" begin
    start = 12

    for algo in allalgorithms
      res = algo(neighbours, start, 1; timeout = 0.0)
      @test res.status == :timeout
      @test res.path == [start]
    end
  end

  @testset "all algorithms success" begin
    start = 12

    for algo in allalgorithms
      res = algo(neighbours, start, 1)
      @test res.status == :success
      @test res.path == [12, 6, 3, 10, 5, 16, 8, 4, 2, 1]
    end
  end

  @testset "all algorithms disable closedset" begin
    start = 12

    for algo in [
      astar,
      memory_bounded_astar,
      bidirectional,
      depthfirst,
      breadthfirst,
      iterative_deepening,
    ]
      res = algo(neighbours, start, 1, enable_closedset = false)
      @test res.status == :success
      # the expanded states are counted even without a closed set
      @test res.closedsetsize >= length(res.path) - 1
    end

    for algo in [idastar, parallel_idastar, bounded, anytime_astar]
      res = algo(neighbours, start, 1, enable_closedset = false)
      @test res.status == :success
      @test res.path == [12, 6, 3, 10, 5, 16, 8, 4, 2, 1]
      @test res.closedsetsize > 0
    end
  end

  @testset "all algorithms accept the same arguments" begin
    start = 12

    for algo in allalgorithms, enable_closedset in (true, false)
      # the only argument that isn't always accepted
      isgoal = algo == bidirectional ? defaultisgoal : (n, goal) -> n == goal
      res = algo(
        neighbours,
        start,
        1;
        heuristic,
        cost = (a, b) -> 1,
        isgoal,
        key = string,
        timeout = 60,
        maxcost = 100,
        upperbound = 100,
        enable_closedset,
        reopen_closedset = true,
        weight = 1,
      )
      @test res.status == :success
      @test res.path == [12, 6, 3, 10, 5, 16, 8, 4, 2, 1]
      @test res.cost == 9
    end
  end

  @testset "all algorithms reject unknown arguments" begin
    for algo in allalgorithms
      @test_throws MethodError algo(neighbours, 12, 1; heuristics = heuristic)
    end
  end
end
