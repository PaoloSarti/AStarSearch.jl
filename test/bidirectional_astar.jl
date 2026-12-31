@testset "Bidirectional A*" begin
  # -1 = no edge
  matrix_neighbours(weights) = i -> findall(>=(0), weights[i, :])
  matrix_predecessors(weights) = i -> findall(>=(0), weights[:, i])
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

  @testset "random directed graphs, optimal cost" begin
    rng = MersenneTwister(8)
    failures = 0
    reached = 0
    for i = 1:1000
      n = rand(rng, 2:9)
      # with and without costs that are all the same, or that can be 0
      costs = (1:1, 1:9, 0:9)[mod1(i, 3)]
      density = rand(rng, (0.15, 0.3, 0.5))
      weights = [a != b && rand(rng) < density ? rand(rng, costs) : -1 for a = 1:n, b = 1:n]
      cost(a, b) = weights[a, b]
      dist = distances(weights)
      start, goal = rand(rng, 1:n), rand(rng, 1:n)
      best = dist[start, goal]
      reached += isfinite(best)

      # half of the real cost is consistent for both the arguments
      half(a, b) = dist[a, b] / 2
      # random underestimates, usually inconsistent
      random = [isfinite(d) ? rand(rng, 0:Int(d)) : rand(rng, 0:50) for d in dist]
      for (heuristic, needs_reopen) in (
          (defaultheuristic, false),
          (half, false),
          # the exact cost, infinite if there is no path
          ((a, b) -> dist[a, b], false),
          # it ignores the second argument
          ((a, _) -> half(a, goal), false),
          ((a, b) -> random[a, b], true),
        ),
        reopen_closedset in (needs_reopen ? (true,) : (false, true)),
        enable_closedset in (true, false),
        maxcost in (Inf, best, best - 1)

        found = isfinite(best) && maxcost >= best
        # without a closed set the search might never end, like with `astar`
        !enable_closedset && (!found || 0 in weights) && continue
        res = bidirectional_astar(
          matrix_neighbours(weights),
          start,
          goal;
          heuristic,
          cost,
          predecessors = matrix_predecessors(weights),
          timeout = 30.0,
          maxcost,
          reopen_closedset,
          enable_closedset,
        )
        ok =
          found ?
          res.status == :success &&
          res.cost == best &&
          res.path[1] == start &&
          res.path[end] == goal : res.status == :nopath && res.path[1] == start
        failures += !(ok && pathcost(weights, res.path) == res.cost && res.opensetsize >= 0)
      end

      for weight in (0.5, 1.5, 3)
        res = bidirectional_astar(
          matrix_neighbours(weights),
          start,
          goal;
          heuristic = half,
          cost,
          predecessors = matrix_predecessors(weights),
          weight,
        )
        failures +=
          isfinite(best) ? !(best <= res.cost <= max(weight, 1) * best) :
          res.status != :nopath
      end
    end
    @test failures == 0
    @test reached > 300
  end

  @testset "grids with different costs" begin
    rng = MersenneTwister(9)
    n = 40
    directions = CartesianIndex.([(-1, 0), (1, 0), (0, -1), (0, 1)])
    distance(a, b) = sum(abs.((a - b).I))
    gridneighbours(p) = [p + d for d in directions if all(1 .<= (p + d).I .<= n)]
    start, goal = CartesianIndex(3, 5), CartesianIndex(n - 6, n - 2)
    for _ = 1:20
      costs = rand(rng, 1:4, n, n)
      # it depends on the direction
      cost(a, b) = costs[b]
      best = astar(gridneighbours, start, goal; heuristic = distance, cost)
      for heuristic in (distance, defaultheuristic)
        res = bidirectional_astar(gridneighbours, start, goal; heuristic, cost)
        @test res.status == :success
        @test res.cost == best.cost == sum(costs[p] for p in res.path[2:end])
      end
    end
  end

  @testset "fewer states than astar without a heuristic" begin
    n = 201
    center = CartesianIndex(101, 101)
    directions = CartesianIndex.([(-1, 0), (1, 0), (0, -1), (0, 1)])
    gridneighbours(p) = [p + d for d in directions if all(1 .<= (p + d).I .<= n)]
    goal = center + CartesianIndex(50, 0)
    best = astar(gridneighbours, center, goal)
    res = bidirectional_astar(gridneighbours, center, goal)
    @test res.cost == best.cost == 50
    @test res.closedsetsize < 0.6 * best.closedsetsize
  end

  @testset "the start is the goal" begin
    res = bidirectional_astar(n -> [n + 1], 3, 3; predecessors = n -> [n - 1])
    @test res.status == :success
    @test res.path == [3]
    @test res.cost == 0
  end

  @testset "it ends as soon as one of the sides has no more states" begin
    # infinite states from the start, none before the goal
    res = bidirectional_astar(n -> [n + 1], 0, -1; predecessors = n -> Int[], timeout = 30)
    @test res.status == :nopath
    @test res.path[1] == 0
  end

  @testset "timeout" begin
    # waits when a state is expanded
    function slow(neighbours, state; timeout)
      return function (s)
        s == state && sleep(2timeout)
        return neighbours(s)
      end
    end
    # the direct path is found immediately, but there is a cheaper one
    weights = fill(-1, 5, 5)
    weights[1, 5] = 100
    for i = 1:4
      weights[i, i + 1] = 1
    end
    timeout = 0.5
    solve(neighbours) = bidirectional_astar(
      neighbours,
      1,
      5;
      cost = (a, b) -> weights[a, b],
      predecessors = matrix_predecessors(weights),
      timeout,
    )
    neighbours = matrix_neighbours(weights)
    @test solve(neighbours).cost == 4
    res = solve(slow(neighbours, 1; timeout))
    @test res.status == :timeout
    @test res.path == [1, 5]
    @test res.cost == 100
  end

  @testset "wrong arguments" begin
    line(n) = [n - 1, n + 1]
    @test_throws "Use `astar`" bidirectional_astar(line, 0, 3; isgoal = (a, b) -> a == b)
    @test_throws MethodError bidirectional_astar(line, 0, "3")

    # the moves can't be undone, and there are no `predecessors`
    @test_throws "`predecessors`" bidirectional_astar(n -> [n + 1, n + 2], 0, -6)
  end

  @testset "cost and heuristic of different types" begin
    line(n) = [n - 1, n + 1]
    distance(a, b) = abs(a - b)

    res = @inferred bidirectional_astar(line, 0, 3)
    @test res.cost === 3
    res = bidirectional_astar(line, 0, 3; heuristic = distance, cost = (a, b) -> 1.5)
    @test res.cost === 4.5
    # the wider type is only found during the search
    res = bidirectional_astar(line, 0, 6; cost = (a, b) -> 1 < a < 4 ? 0.5 : 1)
    @test res.cost === 5.0
    res = bidirectional_astar(line, 0, 6; heuristic = (a, b) -> a == 1 ? 0.5 : 0)
    @test res.status == :success
    @test res.cost === 6.0

    # small and unsigned integers
    for T in (Int8, UInt8, UInt64),
      heuristic in (distance, (a, _) -> max(a, 80) - min(a, 80))

      res = bidirectional_astar(
        line,
        0,
        80;
        heuristic = (a, b) -> T(heuristic(a, b)),
        cost = (a, b) -> one(T),
        weight = one(T),
      )
      @test res.status == :success
      # the cost is never a smaller integer than `Int64`, that could overflow
      @test res.cost === promote_type(T, Int64)(80)
      @test res.path == 0:80
    end

    # the goal is converted to the type of the start
    @test bidirectional_astar(line, 0, 3.0).path == 0:3
  end

  @testset "states with the same hash" begin
    next(s) = [SameHash(s.value + 1), SameHash(s.value + 2)]
    predecessors(s) = [SameHash(s.value - 1), SameHash(s.value - 2)]
    solve(; kwargs...) =
      bidirectional_astar(next, SameHash(0), SameHash(6); predecessors, kwargs...)
    @test length(solve().path) == 4
    # with `hash` the start and the goal have the same key, but they aren't equivalent
    @test_throws "same `key`" solve(key = hash)
  end

  @testset "only a custom key can merge different states" begin
    @test !AStarSearch._differ(identity)(1, 2)
    @test AStarSearch._differ(hash)(1, 2)
    @test !AStarSearch._differ(hash)(1, 1)
  end

  @testset "a key that merges equivalent states" begin
    # directed graphs that are the same after swapping the coordinates, with the goal on the diagonal
    mirrorkey(p) = minmax(p...)
    mirror((x, y)) = (y, x)
    distance(a, b) = cld(maximum(abs, a .- b), 2)
    rng = MersenneTwister(1)
    # some states have two equivalent neighbours, with different costs: (1, 2) has (2, 3) and (3, 2)
    steps = ((1, 0), (0, 1), (-1, 0), (0, -1), (1, 1), (2, 0), (0, 2))
    for _ = 1:500
      n = rand(rng, 2:6)
      cells = vec([(x, y) for x = 1:n, y = 1:n])
      costs = Dict{NTuple{2, Tuple{Int, Int}}, Int}()
      for a in cells, step in steps
        b = a .+ step
        if b in cells && !haskey(costs, (a, b)) && rand(rng) < 0.6
          costs[a, b] = costs[mirror(a), mirror(b)] = rand(rng, 1:3)
        end
      end
      next(a) = [b for b in cells if haskey(costs, (a, b))]
      predecessors(b) = [a for a in cells if haskey(costs, (a, b))]
      cost(a, b) = costs[a, b]
      start = rand(rng, cells)
      goal = (rand(rng, 1:n) .* (1, 1))
      best = astar(next, start, goal; cost)
      for (weight, kwargs) in [
        (1, (;)),
        (1, (; heuristic = distance)),
        (1, (; heuristic = distance, reopen_closedset = true)),
        # a heuristic that ignores its second argument
        (1, (; heuristic = (a, _) -> distance(a, goal))),
        (2, (; heuristic = distance, weight = 2)),
      ]
        res = bidirectional_astar(
          next,
          start,
          goal;
          cost,
          predecessors,
          key = mirrorkey,
          kwargs...,
        )
        @test res.status == best.status
        best.status == :success || continue
        @test best.cost <= res.cost <= weight * best.cost
        @test res.path[1] == start && res.path[end] == goal
        # the path only has real moves
        moves = collect(zip(res.path, res.path[2:end]))
        @test all(move -> haskey(costs, move), moves)
        @test res.cost == sum(move -> costs[move], moves; init = 0)
      end
    end

    # the goal must be different from the other states: here (1, 2) is found instead of it
    grid(p) = [p .+ d for d in ((1, 0), (0, 1), (-1, 0), (0, -1))]
    @test_throws "same `key`" bidirectional_astar(grid, (0, 2), (2, 1); key = mirrorkey)
  end

  @testset "type stability" begin
    line((x, y)) = [(x + 1, y), (x - 1, y), (x, y + 1), (x, y - 1)]
    distance(a, b) = abs(a[1] - b[1]) + abs(a[2] - b[2])
    res = @inferred bidirectional_astar(line, (1, 1), (5, 5); heuristic = distance)
    @test res isa AStarResult{Tuple{Int, Int}, Int64}
    @test res.cost == 8
    res = @inferred bidirectional_astar(
      line,
      (1, 1),
      (5, 5);
      heuristic = (a, b) -> hypot((a .- b)...),
      cost = (a, b) -> 1.5,
      key = string,
      timeout = 60,
      maxcost = 100,
      reopen_closedset = true,
      weight = 1.5,
      predecessors = s -> line(s),
    )
    @test res isa AStarResult{Tuple{Int, Int}, Float64}
    @test 12 <= res.cost <= 18
  end
end
