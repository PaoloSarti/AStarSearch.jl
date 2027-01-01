@testset "Upper bound" begin
  bestpathsearches = [
    astar,
    (args...; kw...) -> parallel_astar(args...; ntasks = 3, kw...),
    idastar,
    parallel_idastar,
    memory_bounded_astar,
    (args...; kw...) -> memory_bounded_astar(args...; maxstates = 3, kw...),
    anytime_astar,
    bidirectional_astar,
  ]
  uninformed = [breadthfirst, depthfirst, iterative_deepening]
  line(n) = [n - 1, n + 1]
  distance(a, b) = abs(a - b)

  @testset "only strictly cheaper paths are found" begin
    for search in (bestpathsearches..., uninformed...)
      for upperbound in (6, 5.5, typemax(Int), 1e300, Inf)
        # the line is infinite in both directions
        search === depthfirst && upperbound > 6 && continue
        res = search(line, 0, 5; heuristic = distance, upperbound)
        @test res.status == :success
        @test res.path == 0:5
        @test res.cost === 5
      end
      for upperbound in (5, 5.0, 4, 0, -1)
        res = search(line, 0, 5; heuristic = distance, upperbound)
        @test res.status == :nopath
        @test res.path[1] == 0
        @test res.cost < 5
      end
      # the limit with the lowest cost is the one that matters
      @test search(line, 0, 5; upperbound = 10, maxcost = 5).cost == 5
      @test search(line, 0, 5; upperbound = 10, maxcost = 4).status == :nopath
      @test search(line, 0, 5; upperbound = 5, maxcost = 10).status == :nopath
      # a path without moves costs 0
      @test search(line, 0, 0; upperbound = 1).path == [0]
      @test search(line, 0, 0; upperbound = 0).status == :nopath
      @test_throws ArgumentError search(line, 0, 5; upperbound = NaN)
      @test_throws ArgumentError search(line, 0, 5; maxcost = NaN)
      @test_throws ArgumentError search(line, 0, 5; timeout = NaN)
    end
  end

  @testset "the states that can't lead to a cheaper path aren't stored" begin
    grid((x, y)) = [(x + 1, y), (x - 1, y), (x, y + 1), (x, y - 1)]
    manhattan(a, b) = abs(a[1] - b[1]) + abs(a[2] - b[2])
    stored(res) = res.closedsetsize + res.opensetsize
    for weight in (1, 2)
      search(; kw...) = astar(grid, (0, 0), (20, 0); heuristic = manhattan, weight, kw...)
      # only the ones in the straight line are useful, and the goal is in neither set
      @test stored(search()) > 60
      @test stored(search(upperbound = 21)) == 20
      # with `maxcost` the others are stored too
      @test stored(search(maxcost = 20)) > 60
      @test stored(search(upperbound = 20)) == 1
    end
    # it isn't necessary to visit everything within the bound from both sides
    forward = astar(grid, (0, 0), (20, 0); upperbound = 20)
    both = bidirectional_astar(grid, (0, 0), (20, 0); upperbound = 20)
    @test forward.status == both.status == :nopath
    @test both.closedsetsize < 0.6 * forward.closedsetsize
    # `idastar` doesn't start the iterations over the bound
    @test idastar(grid, (0, 0), (20, 0); heuristic = manhattan, upperbound = 20).closedsetsize ==
          1
  end

  @testset "random graphs" begin
    rng = MersenneTwister(10)
    searches = (bestpathsearches..., uninformed...)
    failures = zeros(Int, length(searches))
    for _ = 1:3000
      n = rand(rng, 2:9)
      # moves that cost 0 can make loops that don't cost anything
      step = rand(rng, (1, 0.5))
      moves = Dict(
        (i, j) => step * rand(rng, 0:6) for i = 1:n, j = 1:n if i != j && rand(rng) < 0.4
      )
      exact = [i == j ? 0.0 : Float64(get(moves, (i, j), Inf)) for i = 1:n, j = 1:n]
      for k = 1:n, i = 1:n, j = 1:n
        exact[i, j] = min(exact[i, j], exact[i, k] + exact[k, j])
      end
      best = exact[1, n]
      # A part of the real cost is a consistent heuristic. Without the closed set, or if the closed
      # states are visited again, being optimistic is enough
      reopen_closedset = rand(rng, Bool)
      consistent = !reopen_closedset
      part = consistent ? fill(rand(rng, (0, 0.5, 0.8, 1)), n, n) : rand(rng, n, n)
      heuristic(i, j) = part[i, j] == 0 ? 0.0 : part[i, j] * exact[i, j]
      weight = rand(rng, (1, 1.5, 3))
      known = isfinite(best) ? best : 5.0
      for upperbound in (known - step, known, known + step / 2, known + step, Inf)
        for (s, search) in enumerate(searches)
          extra =
            search === bidirectional_astar ?
            (; predecessors = j -> [i for i = 1:n if haskey(moves, (i, j))]) : (;)
          # the timeout only avoids blocking the tests in case of regressions
          res = search(
            i -> [j for j = 1:n if haskey(moves, (i, j))],
            1,
            n;
            heuristic,
            cost = (i, j) -> moves[i, j],
            weight,
            upperbound,
            reopen_closedset,
            timeout = 30,
            extra...,
          )
          right = if best < upperbound
            res.status == :success &&
              res.cost < upperbound &&
              res.path[1] == 1 &&
              res.path[end] == n &&
              res.cost == sum(moves[m] for m in zip(res.path, res.path[2:end]); init = 0) &&
              (s > length(bestpathsearches) || res.cost <= weight * best + 1e-9)
          else
            res.status == :nopath
          end
          failures[s] += !right
        end
      end
    end
    @test failures == zeros(length(searches))
  end

  @testset "optimistic heuristic that isn't consistent" begin
    # B is expanded from S before finding the cheaper path through A, that is the only one within
    # the bound
    edges = Dict((:s, :a) => 1, (:a, :b) => 1, (:s, :b) => 3, (:b, :g) => 4)
    h = Dict(:s => 0, :a => 5, :b => 0, :g => 0)
    neighbours(s) = [b for b in (:a, :b, :g) if haskey(edges, (s, b))]
    for search in bestpathsearches[1:(end - 1)]
      options = (; heuristic = (s, _) -> h[s], cost = (a, b) -> edges[(a, b)])
      res = search(neighbours, :s, :g; options..., upperbound = 7)
      @test res.path == [:s, :a, :b, :g]
      @test search(neighbours, :s, :g; options..., upperbound = 6).status == :nopath
    end
  end

  @testset "improve a path that is already known" begin
    # each search starts from the cost of the previous one
    grid((x, y)) = [(x + a, y + b) for (a, b) in ((1, 0), (0, 1), (1, 1))]
    cost(a, b) = 1 + (7b[1] + 13b[2]) % 9
    heuristic((x, y), (gx, gy)) = x > gx || y > gy ? 10^6 : max(gx - x, gy - y)
    goal = (15, 15)
    best = astar(grid, (0, 0), goal; heuristic, cost).cost
    upperbound = Inf
    for weight in (10, 3, 1)
      res = astar(grid, (0, 0), goal; heuristic, cost, weight, upperbound)
      if res.status == :success
        @test res.cost < upperbound
        upperbound = res.cost
      end
    end
    @test upperbound == best
    res = anytime_astar(grid, (0, 0), goal; heuristic, cost, upperbound = best + 1)
    @test res.cost == best
    @test res.bound == 1
    @test anytime_astar(grid, (0, 0), goal; heuristic, cost, upperbound).bound == Inf
  end
end
