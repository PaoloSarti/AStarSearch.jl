@testset "Memory-bounded A*" begin
  # -1 = no edge
  matrix_neighbours(weights) = i -> findall(>=(0), weights[i, :])
  pathcost(weights, path) =
    sum((weights[a, b] for (a, b) in zip(path, path[2:end])); init = 0)

  # best costs between every pair of states
  function distances(weights)
    n = size(weights, 1)
    dist = [a == b ? 0.0 : weights[a, b] >= 0 ? weights[a, b] : Inf for a = 1:n, b = 1:n]
    for k = 1:n, a = 1:n, b = 1:n
      dist[a, b] = min(dist[a, b], dist[a, k] + dist[k, b])
    end
    return dist
  end

  directions = CartesianIndex.([(-1, 0), (1, 0), (0, -1), (0, 1)])
  manhattan(a, b) = sum(abs.((a - b).I))

  @testset "random directed graphs, optimal cost" begin
    rng = MersenneTwister(10)
    failures = 0
    reached = 0
    for i = 1:1000
      n = rand(rng, 2:9)
      # all the same, a few different ones also free, almost all different
      costs = (1:1, 0:9, 1:1000)[mod1(i, 3)]
      density = rand(rng, (0.15, 0.3, 0.5))
      weights = [a != b && rand(rng) < density ? rand(rng, costs) : -1 for a = 1:n, b = 1:n]
      cost(a, b) = weights[a, b]
      dist = distances(weights)
      start, goal = rand(rng, 1:n), rand(rng, 1:n)
      best = dist[start, goal]
      reached += isfinite(best)

      # random underestimates, usually inconsistent
      random = [isfinite(d) ? rand(rng, 0:Int(d)) : rand(rng, 0:50) for d in dist]
      for (heuristic, needs_reopen) in (
          (defaultheuristic, false),
          ((a, b) -> dist[a, b] / 2, false),
          # the exact cost, infinite if there is no path
          ((a, b) -> dist[a, b], false),
          ((a, b) -> random[a, b], true),
        ),
        reopen_closedset in (needs_reopen ? (true,) : (false, true)),
        maxstates in (1, 3, 6),
        # disabled, with many collisions, more than the states
        tablesize in (0, 3, 100),
        maxcost in (Inf, max(best - 1, 0)),
        weight in (needs_reopen ? (1,) : (1, 1.5, 3))

        # the best path could fit in `maxcost` while the one with a weight doesn't
        weight > 1 && maxcost < Inf && continue
        res = memory_bounded_astar(
          matrix_neighbours(weights),
          start,
          goal;
          heuristic,
          cost,
          maxstates,
          tablesize,
          maxcost,
          reopen_closedset,
          weight,
          timeout = 30.0,
        )
        ok =
          isfinite(best) && maxcost >= best ?
          res.status == :success &&
          best <= res.cost <= weight * best &&
          res.path[end] == goal : res.status == :nopath
        ok &= res.path[1] == start && all(in(1:n), res.path) && res.opensetsize >= 0
        failures += !(ok && pathcost(weights, res.path) == res.cost)
      end
    end
    @test failures == 0
    @test reached > 300
  end

  @testset "it is the same as astar below the limit" begin
    n = 20
    gridneighbours(p) = [p + d for d in directions if all(1 .<= (p + d).I .<= n)]
    start, goal = CartesianIndex(1, 1), CartesianIndex(n, 5)
    best = astar(gridneighbours, start, goal; heuristic = manhattan)
    res = memory_bounded_astar(gridneighbours, start, goal; heuristic = manhattan)
    @test all(
      getfield(res, field) == getfield(best, field) for field in fieldnames(AStarResult)
    )
  end

  @testset "a higher limit avoids repeated visits" begin
    # a tree where the goal is the last leaf: every state is expanded
    next(n) = n < 2^12 ? [2n, 2n + 1] : Int[]
    goal = 2^13 - 1
    search(maxstates) = memory_bounded_astar(next, 1, goal; maxstates)
    results = map(search, (1, 100, 10^4))
    @test all(res -> res.status == :success && res.cost == 12, results)
    @test results[1].closedsetsize > results[2].closedsetsize > results[3].closedsetsize
  end

  @testset "the limit goes further when the costs are almost all different" begin
    # a tree where the goal is the last leaf, and it's also the most expensive one
    rng = MersenneTwister(11)
    next(n) = n < 2^10 ? [2n, 2n + 1] : Int[]
    goal = 2^11 - 1
    costs = [rand(rng) + (n == goal) for n = 1:goal]
    cost(a, b) = costs[b]
    best = astar(next, 1, goal; cost)
    for maxstates in (100, 1000)
      res = memory_bounded_astar(next, 1, goal; cost, maxstates)
      @test res.status == :success
      @test res.path == best.path
      # raising the limit to one cost at a time would expand many more states
      @test res.closedsetsize < 5 * goal
    end
  end

  @testset "deep paths don't overflow the stack" begin
    n = 20_000
    res = memory_bounded_astar(
      i -> i < n ? [i + 1] : Int[],
      0,
      n;
      heuristic = (i, goal) -> goal - i,
      maxstates = 10,
    )
    @test res.status == :success
    @test res.path == 0:n
  end

  @testset "timeout" begin
    next(n) = [n + 1]
    distance(n, goal) = goal - n
    function slownext(n)
      n == 6 && sleep(0.6)
      return next(n)
    end
    # the best state is found after the limit
    res = memory_bounded_astar(
      slownext,
      0,
      10^9;
      heuristic = distance,
      timeout = 0.5,
      maxstates = 3,
    )
    @test res.status == :timeout
    @test res.path == 0:(length(res.path) - 1)
    @test length(res.path) > 6
    @test res.cost == length(res.path) - 1
  end

  @testset "cost and heuristic of different types" begin
    next(n) = [n + 1]
    # the wider type is only found after the limit
    res = memory_bounded_astar(next, 0, 5; cost = (a, b) -> a < 4 ? 1 : 0.5, maxstates = 2)
    @test res.cost === 4.5
    res = memory_bounded_astar(
      next,
      0,
      5;
      heuristic = (n, _) -> n == 4 ? 0.5 : 0,
      maxstates = 2,
    )
    @test res.status == :success
    @test res.cost === 5.0
    # small integers become `Int64`, so that the costs don't overflow
    res = memory_bounded_astar(
      next,
      0,
      80;
      heuristic = (n, goal) -> Int8(goal - n),
      cost = (a, b) -> Int8(1),
      weight = Int8(1),
      maxstates = 2,
    )
    @test res.cost === 80
  end

  @testset "strings as hashes" begin
    res = memory_bounded_astar(n -> [n + 1, n - 1], 0, 6; key = string, maxstates = 4)
    @test res.path == 0:6
  end
end
