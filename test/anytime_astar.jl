@testset "Anytime A*" begin
  matrix_neighbours(weights) = i -> findall(>(0), weights[i, :])
  pathcost(weights, path) =
    sum((weights[a, b] for (a, b) in zip(path, path[2:end])); init = 0)

  # best costs from every state to the last one, or nothing
  function bestcosts(weights)
    return map(axes(weights, 1)) do i
      res = astar(
        matrix_neighbours(weights),
        i,
        size(weights, 1);
        cost = (a, b) -> weights[a, b],
      )
      return res.status == :success ? res.cost : nothing
    end
  end

  @testset "random weighted graphs, optimal cost" begin
    rng = MersenneTwister(6)
    failures = 0
    for _ = 1:1000
      n = 8
      weights = [rand(rng) < 0.35 ? rand(rng, 1:9) : 0 for _ = 1:n, _ = 1:n]
      best = bestcosts(weights)
      # random underestimates, usually inconsistent
      h = [isnothing(b) ? rand(rng, 0:50) : rand(rng, 0:b) for b in best]
      for weight in (1, 1.5, 3),
        reopen_closedset in (true, false),
        enable_closedset in (true, false)

        # without a closed set the search never ends if there is no path
        !enable_closedset && isnothing(best[1]) && continue
        res = anytime_astar(
          matrix_neighbours(weights),
          1,
          n;
          heuristic = (i, _) -> h[i],
          cost = (a, b) -> weights[a, b],
          timeout = 30.0,
          weight,
          reopen_closedset,
          enable_closedset,
        )
        ok =
          isnothing(best[1]) ? res.status == :nopath && res.bound == Inf :
          res.status == :success &&
          res.cost == best[1] == pathcost(weights, res.path) &&
          res.bound == 1 &&
          res.opensetsize == 0 &&
          res.path[1] == 1 &&
          res.path[end] == n
        failures += !ok
      end
    end
    @test failures == 0
  end

  # Stops the search after a number of expansions, by waiting until the time is over
  function interrupted(neighbours, expansions; timeout = 0.02)
    count = 0
    return function (state)
      count += 1
      count == expansions && sleep(2timeout)
      return neighbours(state)
    end
  end

  @testset "the bound is right when the time is over" begin
    rng = MersenneTwister(7)
    n = 12
    directions = CartesianIndex.([(-1, 0), (1, 0), (0, -1), (0, 1)])
    distance(a, b) = sum(abs.((a - b).I))
    gridneighbours(p) = [p + d for d in directions if all(1 .<= (p + d).I .<= n)]
    start, goal = CartesianIndex(1, 1), CartesianIndex(n, n)
    # compile it, so that it doesn't count for the timeout
    anytime_astar(gridneighbours, start, goal; heuristic = distance, timeout = 1)
    interruptions = 0
    for expansions = 30:15:300
      costs = rand(rng, 1:5, n, n)
      cost(a, b) = costs[b]
      best = astar(gridneighbours, start, goal; heuristic = distance, cost).cost
      res = anytime_astar(
        interrupted(gridneighbours, expansions; timeout = 0.05),
        start,
        goal;
        heuristic = distance,
        cost,
        timeout = 0.05,
      )
      if res.status == :success
        @test res.cost == sum(costs[p] for p in res.path[2:end])
        @test res.path[end] == goal
        @test best <= res.cost <= res.bound * best
        interruptions += res.bound > 1
        @test (res.bound > 1) == (res.opensetsize > 0)
      end
    end
    @test interruptions > 0
  end

  @testset "timeout before reaching the goal" begin
    next(n) = [n + 1]
    distance(n, goal) = goal - n
    res = anytime_astar(interrupted(next, 4), 0, 1000; heuristic = distance, timeout = 0.02)
    @test res.status == :timeout
    @test res.path == 0:res.cost
    @test res.cost < 1000
    @test res.bound == Inf
    @test res.opensetsize == 1
  end

  @testset "the start is the goal" begin
    res = anytime_astar(n -> [n + 1], 1, 1; timeout = 0)
    @test res.status == :success
    @test res.path == [1]
    @test res.cost == 0
    @test res.bound == 1
    @test res.closedsetsize == 0
  end

  @testset "maxcost" begin
    next(n) = [n - 1, n + 1]
    distance(n, goal) = abs(goal - n)
    @test anytime_astar(next, 0, 5; heuristic = distance, maxcost = 5).cost == 5
    res = anytime_astar(next, 0, 5; heuristic = distance, maxcost = 3)
    @test res.status == :nopath
    @test res.path == [0, 1, 2, 3]
    @test res.cost == 3
  end

  @testset "cost and heuristic of different types" begin
    next(n) = [n + 1]
    distance(n, goal) = goal - n
    @test anytime_astar(next, 0, 3).cost === 3
    @test anytime_astar(next, 0, 3; weight = 1.5).cost === 3
    @test anytime_astar(next, 0, 3; cost = (a, b) -> 0.5).cost === 1.5
    @test anytime_astar(next, 0, 3; cost = (a, b) -> 1 // 3).cost === 1 // 1
    # type unstable functions, where the wider type is only found during the search
    @test anytime_astar(next, 0, 3; cost = (a, b) -> a < 2 ? 1 : 0.5).cost === 2.5
    @test anytime_astar(next, 0, 3; heuristic = (n, _) -> n < 2 ? 0 : 0.5).cost === 3.0
  end

  @testset "the weight can't be lower than 1" begin
    for weight in (0, 0.9, NaN, Inf)
      @test_throws ArgumentError anytime_astar(n -> [n + 1], 0, 3; weight)
    end
  end
end
