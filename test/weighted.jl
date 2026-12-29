@testset "Weight" begin
  @testset "the cost is at most weight times the best one" begin
    rng = MersenneTwister(4)
    n = 30
    directions = CartesianIndex.([(-1, 0), (1, 0), (0, -1), (0, 1)])
    distance(a, b) = sum(abs.((a - b).I))
    start, goal = CartesianIndex(1, 1), CartesianIndex(n, n)
    fewer = 0
    worse = 0
    for _ = 1:20
      costs = rand(rng, 1:4, n, n)
      gridneighbours(p) = [p + d for d in directions if all(1 .<= (p + d).I .<= n)]
      cost(a, b) = costs[b]
      best = astar(gridneighbours, start, goal; heuristic = distance, cost)
      for weight in (1.5, 2, 3)
        res = astar(gridneighbours, start, goal; heuristic = distance, cost, weight)
        @test res.status == :success
        @test best.cost <= res.cost <= weight * best.cost
        @test res.cost == sum(costs[p] for p in res.path[2:end])
        # the same as multiplying the heuristic
        same = astar(
          gridneighbours,
          start,
          goal;
          heuristic = (a, b) -> weight * distance(a, b),
          cost,
        )
        @test res.path == same.path
        worse += res.cost > best.cost
        fewer += res.closedsetsize < best.closedsetsize
      end
    end
    @test worse > 0
    @test fewer == 60
  end

  @testset "idastar" begin
    # not consistent, but idastar only needs an optimistic heuristic
    rng = MersenneTwister(5)
    failures = 0
    for _ = 1:500
      weights = [rand(rng) < 0.35 ? rand(rng, 1:9) : 0 for _ = 1:8, _ = 1:8]
      neighbours(i) = findall(>(0), weights[i, :])
      cost(a, b) = weights[a, b]
      best = map(1:8) do i
        res = astar(neighbours, i, 8; cost)
        return res.status == :success ? res.cost : nothing
      end
      isnothing(best[1]) && continue
      h = [isnothing(b) ? 50 : rand(rng, 0:b) for b in best]
      for weight in (1.5, 2, 3)
        res = idastar(neighbours, 1, 8; heuristic = (i, _) -> h[i], cost, weight)
        failures += !(res.status == :success && res.cost <= weight * best[1])
      end
    end
    @test failures == 0
  end
end
