struct SameHash
  value::Int
end
Base.hash(::SameHash, h::UInt) = hash(1, h)

@testset "Correctness" begin
  # reference distances from every state to the goal of a dense weight matrix (0 = no edge)
  function distances_to(weights, goal)
    n = size(weights, 1)
    dist = fill(Inf, n)
    dist[goal] = 0
    for _ = 1:n, i = 1:n, j = 1:n
      if weights[i, j] > 0
        dist[i] = min(dist[i], weights[i, j] + dist[j])
      end
    end
    return dist
  end

  random_weights(rng, n, density) =
    [rand(rng) < density ? rand(rng, 1:9) : 0 for _ = 1:n, _ = 1:n]

  matrix_neighbours(weights) = i -> findall(>(0), weights[i, :])

  pathcost(weights, path) =
    sum((weights[a, b] for (a, b) in zip(path, path[2:end])); init = 0)

  @testset "unlimited depth, each state is expanded at most once" begin
    n = 12
    directions = CartesianIndex.([(-1, 0), (1, 0), (0, -1), (0, 1)])
    goal = CartesianIndex(n, n)
    for algorithm in [breadthfirst, depthfirst]
      expansions = 0
      function gridneighbours(p)
        expansions += 1
        return [p + d for d in directions if all(1 .<= (p + d).I .<= n)]
      end
      res = algorithm(gridneighbours, CartesianIndex(1, 1), goal)
      @test res.status == :success
      @test expansions <= n^2
    end
  end

  @testset "depth limited search reaches states again from a shorter path" begin
    # 2 is found first through 3, too deep to reach the goal within the limit
    graph = Dict(1 => [3, 2], 3 => [2], 2 => [4], 4 => Int[])
    for algorithm in [depthfirst, breadthfirst, iterative_deepening]
      res = algorithm(n -> graph[n], 1, 4; maxdepth = 2)
      @test res.status == :success
      @test res.path == [1, 2, 4]
    end
  end

  @testset "uninformed searches return the cost of their path" begin
    # the direct move to 4 is the most expensive path
    weights = Dict((1, 4) => 10, (1, 2) => 1, (2, 3) => 1, (3, 4) => 1)
    graph = Dict(1 => [2, 4], 2 => [3], 3 => [4], 4 => Int[])
    neighbours(n) = graph[n]
    cost(a, b) = weights[a, b]
    @test astar(neighbours, 1, 4; cost).cost == 3
    @test breadthfirst(neighbours, 1, 4; cost).cost == 10
    @test iterative_deepening(neighbours, 1, 4; cost).cost == 10
    @test depthfirst(neighbours, 1, 4; cost).cost == 3
    for algorithm in [depthfirst, breadthfirst, iterative_deepening]
      # by default it is the number of steps
      res = algorithm(neighbours, 1, 4)
      @test res.cost == length(res.path) - 1
      # the first path is over the limit, but not the other one
      res = algorithm(neighbours, 1, 4; cost, maxcost = 5)
      @test res.path == [1, 2, 3, 4]
      @test res.cost == 3
      @test algorithm(neighbours, 1, 4; cost, maxcost = 2).status == :nopath
      # the path only has the start
      @test algorithm(neighbours, 1, 1; cost).cost == 0
      @test algorithm(neighbours, 1, 5; cost).cost == 0
      @test algorithm(neighbours, 1, 4; cost, timeout = 0).cost == 0
    end

    # a partial path has a cost too
    function slow_neighbours(n)
      sleep(0.02)
      return [n + 1]
    end
    for algorithm in [depthfirst, breadthfirst]
      res = algorithm(slow_neighbours, 0, -1; cost = (a, b) -> 2, timeout = 0.2)
      @test res.status == :timeout
      @test length(res.path) > 1
      @test res.cost == 2 * (length(res.path) - 1)
    end
  end

  @testset "iterative deepening ends when the goal is unreachable" begin
    # the timeout only avoids blocking the tests in case of regressions
    timeout = 30.0
    res = iterative_deepening(n -> [mod(n + 1, 5)], 0, -1; timeout)
    @test res.status == :nopath
    @test res.closedsetsize == 5

    tree(n) = n < 8 ? [2n, 2n + 1] : Int[]
    for enable_closedset in [true, false]
      res = iterative_deepening(tree, 1, -1; timeout, enable_closedset)
      @test res.status == :nopath
      @test res.path == [1]
    end
  end

  @testset "admissible but inconsistent heuristic" begin
    edges = Dict((:start, :a) => 3, (:start, :b) => 1, (:b, :a) => 1, (:a, :goal) => 3)
    h = Dict(:start => 0, :a => 0, :b => 4, :goal => 0)
    neighbours(s) = [b for b in (:a, :b, :goal) if haskey(edges, (s, b))]
    for enable_closedset in [true, false]
      res = astar(
        neighbours,
        :start,
        :goal;
        heuristic = (s, _) -> h[s],
        cost = (a, b) -> edges[(a, b)],
        enable_closedset,
        reopen_closedset = true,
      )
      @test res.status == :success
      @test res.path == [:start, :b, :a, :goal]
      @test res.cost == 5
    end
  end

  @testset "cost and heuristic of different types" begin
    next(n) = [n + 1]
    distance(n, goal) = goal - n

    res = @inferred astar(next, 0, 3)
    @test res.cost === 3

    res = astar(next, 0, 3; cost = (a, b) -> 0.5)
    @test res.status == :success
    @test res.cost === 1.5

    res = astar(next, 0, 3; heuristic = distance, cost = (a, b) -> 1.5)
    @test res.cost === 4.5

    res = astar(next, 0, 3; heuristic = (n, goal) -> 0.5 * distance(n, goal))
    @test res.cost === 3.0

    # type unstable functions, where the wider type is only found during the search
    res = astar(next, 0, 3; cost = (a, b) -> a < 2 ? 1 : 0.5)
    @test res.cost === 2.5

    res = astar(next, 0, 3; heuristic = (n, goal) -> n < 2 ? 0 : 0.5)
    @test res.status == :success
    @test res.cost === 3.0
  end

  @testset "random graphs, fewest steps" begin
    rng = MersenneTwister(1)
    failures = 0
    for _ = 1:2000
      weights = random_weights(rng, 7, 0.25)
      steps = distances_to(weights .> 0, 7)[1]
      neighbours = matrix_neighbours(weights)
      for algorithm in [astar, breadthfirst, iterative_deepening]
        res = algorithm(neighbours, 1, 7; timeout = 30.0)
        ok =
          isfinite(steps) ? res.status == :success && length(res.path) - 1 == steps :
          res.status == :nopath
        failures += !ok
      end
      if isfinite(steps)
        # a limit equal to the optimal depth must be enough
        for algorithm in [depthfirst, breadthfirst, iterative_deepening]
          failures += algorithm(neighbours, 1, 7; maxdepth = Int(steps)).status != :success
        end
      end
    end
    @test failures == 0
  end

  @testset "random weighted graphs, optimal cost" begin
    rng = MersenneTwister(2)
    failures = 0
    for _ = 1:2000
      weights = random_weights(rng, 8, 0.35)
      dist = distances_to(weights, 8)
      # random underestimates, usually inconsistent
      h = [isfinite(d) ? rand(rng, 0:Int(d)) : rand(rng, 0:50) for d in dist]
      # without a heuristic there is no need to reopen states
      dijkstra = astar(matrix_neighbours(weights), 1, 8; cost = (a, b) -> weights[a, b])
      failures += isfinite(dist[1]) && dijkstra.cost != dist[1]
      res = astar(
        matrix_neighbours(weights),
        1,
        8;
        heuristic = (s, _) -> h[s],
        cost = (a, b) -> weights[a, b],
        reopen_closedset = true,
      )
      ok =
        isfinite(dist[1]) ?
        res.status == :success &&
        res.cost == dist[1] &&
        pathcost(weights, res.path) == res.cost : res.status == :nopath
      failures += !ok
    end
    @test failures == 0
  end

  @testset "a cheaper path to an open state replaces the previous one" begin
    # 2 is reached with cost 10 from 1, then with cost 3 from 3, before it is expanded
    weights = [
      0 10 1 0
      0 0 0 20
      0 2 0 0
      0 0 0 0
    ]
    for enable_closedset in (true, false)
      expanded = Int[]
      function neighbours(i)
        push!(expanded, i)
        return matrix_neighbours(weights)(i)
      end
      res = astar(neighbours, 1, 4; cost = (a, b) -> weights[a, b], enable_closedset)
      @test res.status == :success
      @test res.path == [1, 3, 2, 4]
      @test res.cost == 23
      @test expanded == [1, 3, 2]
      # the outdated copy of 2 is not counted
      @test res.opensetsize == 0
      @test res.closedsetsize == (enable_closedset ? 3 : 0)
    end
  end

  @testset "states with the same hash" begin
    # by default the states themselves are the keys, so different ones are never confused
    next(s) = [SameHash(s.value + 1), SameHash(s.value + 2)]
    algorithms = [
      astar,
      parallel_astar,
      idastar,
      parallel_idastar,
      memory_bounded_astar,
      anytime_astar,
      depthfirst,
      breadthfirst,
      iterative_deepening,
    ]
    for algorithm in algorithms
      res = algorithm(next, SameHash(0), SameHash(6); maxcost = 20, timeout = 30)
      @test res.status == :success
      @test res.path[end] == SameHash(6)
      algorithm == depthfirst || @test length(res.path) == 4
    end
    @test astar(next, SameHash(0), SameHash(6); key = hash).status == :nopath
  end

  @testset "equivalent states" begin
    # grids that are the same after swapping the coordinates, with the goal on the diagonal: a cell
    # and its mirror image have the same remaining cost
    mirrorkey(p) = minmax(p...)
    rng = MersenneTwister(1)
    for _ = 1:50
      n = rand(rng, 3:6)
      # 0 is a wall
      costs = rand(rng, 0:5, n, n)
      costs = max.(costs, permutedims(costs))
      goal = (n, n)
      function next(p)
        cells = [p .+ d for d in ((1, 0), (0, 1), (-1, 0), (0, -1))]
        return filter(c -> all(in(1:n), c) && costs[c...] > 0, cells)
      end
      cost(a, b) = costs[b...]
      manhattan(a, b) = sum(abs, a .- b)
      best = astar(next, (1, 2), goal; cost)
      for algorithm in [
        astar,
        parallel_astar,
        idastar,
        parallel_idastar,
        memory_bounded_astar,
        anytime_astar,
      ]
        res = algorithm(next, (1, 2), goal; cost, heuristic = manhattan, key = mirrorkey)
        @test res.status == best.status
        best.status == :success || continue
        @test res.cost == best.cost
        @test res.path[end] == goal
        # the path only has real moves
        @test all(b in next(a) for (a, b) in zip(res.path, res.path[2:end]))
        @test res.cost == sum(cost(a, b) for (a, b) in zip(res.path, res.path[2:end]))
      end
      steps = breadthfirst(next, (1, 2), goal)
      for algorithm in [breadthfirst, iterative_deepening, depthfirst]
        res = algorithm(next, (1, 2), goal; key = mirrorkey)
        @test res.status == steps.status
        algorithm == depthfirst || @test length(res.path) == length(steps.path)
      end
    end
  end

  @testset "hashfn is the deprecated name of key" begin
    next(n) = [n + 1, n - 1]
    for algorithm in [
      astar,
      parallel_astar,
      idastar,
      parallel_idastar,
      memory_bounded_astar,
      anytime_astar,
      bidirectional_astar,
      depthfirst,
      breadthfirst,
      iterative_deepening,
    ]
      calls = Threads.Atomic{Int}(0)
      function countedkey(n)
        Threads.atomic_add!(calls, 1)
        return string(n)
      end
      res = @test_deprecated algorithm(next, 0, 4; hashfn = countedkey)
      @test res.path == 0:4
      @test calls[] > 0
      # the two names can't be used together
      @test_throws ArgumentError algorithm(next, 0, 4; key = string, hashfn = string)
    end
  end

  @testset "arrays as states" begin
    # a piece that moves on a line: the goal can't be reached, so the search only ends if equal
    # states are recognized
    line(i) = [Int(i == j) for j = 1:8]
    next(v) = [line(j) for j in findfirst(==(1), v) .+ (-1, 1) if 1 <= j <= 8]
    for algorithm in [
      astar,
      parallel_astar,
      idastar,
      parallel_idastar,
      breadthfirst,
      depthfirst,
      iterative_deepening,
    ]
      # the timeout only avoids blocking the tests in case of regressions
      @test algorithm(next, line(1), line(8); timeout = 30).path == line.(1:8)
      @test algorithm(next, line(1), line(9); timeout = 30).status == :nopath
    end
  end

  @testset "big arrays as states" begin
    # Julia 1.10 only hashes some of the elements of arrays this big: many of these states have the
    # same hash
    terrain = rand(MersenneTwister(1), Int8.(1:9), 100, 100)
    function grid(p)
      res = copy(terrain)
      res[p] = 0
      return res
    end
    function next(state)
      p = findfirst(==(0), state)
      steps = CartesianIndex.([(-1, 0), (1, 0), (0, -1), (0, 1)])
      return [grid(p + d) for d in steps if checkbounds(Bool, state, p + d)]
    end
    distance(a, b) = sum(abs, (findfirst(==(0), a) - findfirst(==(0), b)).I)
    start, goal = grid(CartesianIndex(1, 1)), grid(CartesianIndex(1, 40))
    res = astar(next, start, goal; heuristic = distance)
    @test res.status == :success
    @test res.cost == 39
  end

  @testset "ties are won by the state further from the start" begin
    # every state of the open grid has the same estimated total cost
    n = 20
    steps = CartesianIndex.([(-1, 0), (1, 0), (0, -1), (0, 1)])
    openneighbours(p) = [p + d for d in steps if all(1 .<= (p + d).I .<= n)]
    distance(a, b) = sum(abs.((a - b).I))
    res = astar(
      openneighbours,
      CartesianIndex(1, 1),
      CartesianIndex(n, n);
      heuristic = distance,
    )
    @test res.cost == 2(n - 1)
    @test res.closedsetsize == 2(n - 1)
  end

  variants = [
    astar,
    parallel_astar,
    idastar,
    parallel_idastar,
    (args...; kw...) -> memory_bounded_astar(args...; maxstates = 4, kw...),
    anytime_astar,
    bidirectional_astar,
  ]

  @testset "maxcost with a weight doesn't miss the paths within the limit" begin
    # with this weight B is expanded from S before finding the cheaper path through A
    edges = Dict((:s, :a) => 1, (:a, :b) => 1, (:s, :b) => 3, (:b, :g) => 4)
    h = Dict(:s => 6, :a => 5, :b => 4, :g => 0)
    neighbours(s) = [b for b in (:a, :b, :g) if haskey(edges, (s, b))]
    options = (; heuristic = (s, _) -> h[s], cost = (a, b) -> edges[(a, b)], weight = 3)
    @test astar(neighbours, :s, :g; options...).cost == 7
    res = astar(neighbours, :s, :g; options..., maxcost = 6)
    @test res.status == :success
    @test res.path == [:s, :a, :b, :g]
    @test res.cost == 6
    @test astar(neighbours, :s, :g; options..., maxcost = 5).status == :nopath

    # more than one cheaper path to a state that was already expanded. The backward search has many
    # states without predecessors, so the forward one ends first
    edges =
      Dict((1, 2) => 6, (1, 3) => 3, (3, 2) => 2, (1, 4) => 3, (4, 2) => 1, (2, 5) => 9)
    h = [4, 1, 5, 6, 0]
    for search in (astar, bidirectional_astar)
      extra =
        search === bidirectional_astar ?
        (;
          predecessors = j ->
            [i for i in (j == 5 ? (6:30) : ()) ∪ (1:4) if i > 5 || haskey(edges, (i, j))]
        ) : (;)
      res = search(
        i -> [j for j = 1:5 if haskey(edges, (i, j))],
        1,
        5;
        heuristic = (i, goal) -> goal == 5 && i <= 5 ? h[i] : 0,
        cost = (i, j) -> get(edges, (i, j), 1),
        weight = 3,
        maxcost = 13,
        extra...,
      )
      @test res.status == :success
      @test res.path == [1, 4, 2, 5]
      @test res.cost == 13
    end

    rng = MersenneTwister(8)
    failures = zeros(Int, length(variants))
    for _ = 1:2000
      n = rand(rng, 4:9)
      weights = random_weights(rng, n, 0.4)
      best = distances_to(weights, n)[1]
      isfinite(best) || continue
      # optimistic and consistent for both sides, since it is a part of the real cost
      exact = reduce(hcat, [distances_to(weights, goal) for goal = 1:n])
      heuristic(a, b) = isfinite(exact[a, b]) ? floor(Int, 0.8 * exact[a, b]) : 1000
      for (i, search) in enumerate(variants), maxcost in (best - 1, best, best + 1)
        extra =
          search === bidirectional_astar ?
          (; predecessors = j -> findall(>(0), weights[:, j])) : (;)
        res = search(
          matrix_neighbours(weights),
          1,
          n;
          heuristic,
          cost = (a, b) -> weights[a, b],
          weight = 3,
          maxcost,
          extra...,
        )
        right =
          maxcost < best ? res.status == :nopath :
          res.status == :success &&
          res.cost <= maxcost &&
          res.cost == pathcost(weights, res.path)
        failures[i] += !right
      end
    end
    @test failures == zeros(length(variants))
  end

  @testset "costs that are small integers don't overflow" begin
    # as UInt8 the best path would cost 200, and the other one 44 instead of 300
    edges = Dict((1, 2) => 0x64, (2, 4) => 0x64, (1, 3) => 0x96, (3, 4) => 0x96)
    neighbours(i) = [j for j = 1:4 if haskey(edges, (i, j))]
    predecessors(j) = [i for i = 1:4 if haskey(edges, (i, j))]
    for search in variants, weight in (1, 0x01, Int8(2))
      extra = search === bidirectional_astar ? (; predecessors) : (;)
      res = search(
        neighbours,
        1,
        4;
        cost = (a, b) -> edges[(a, b)],
        heuristic = (a, b) -> 0x00,
        weight,
        extra...,
      )
      if res.path == [1, 3, 4]
        # with a weight the parallel search can stop at the other path, if it's found first
        @test search === parallel_astar && weight == 2
        @test res.cost === 300
      else
        @test res.path == [1, 2, 4]
        @test res.cost === 200
      end
    end
  end

  # the parallel searches wrap the errors
  function thrown(f)
    err = try
      f()
      nothing
    catch e
      e isa TaskFailedException ? e.task.exception : e
    end
    return err
  end

  @testset "invalid costs, heuristics and weights are errors" begin
    neighbours(n) = [m for m in (n - 1, n + 1) if 0 <= m <= 10]
    for search in variants
      for invalid in (-1, -0.5, NaN)
        err = thrown(() -> search(neighbours, 0, 5; cost = (a, b) -> invalid))
        @test err isa ArgumentError
        @test occursin("$invalid", err.msg)
      end
      @test thrown(() -> search(neighbours, 0, 5; heuristic = (a, b) -> NaN)) isa
            ArgumentError
      for weight in (-1, NaN)
        @test thrown(() -> search(neighbours, 0, 5; weight)) isa ArgumentError
      end
    end
    for search in (breadthfirst, depthfirst, iterative_deepening)
      @test_throws ArgumentError search(neighbours, 0, 5; cost = (a, b) -> -1)
    end
    @test_throws ArgumentError PatternDatabase(
      neighbours,
      1;
      index = identity,
      size = 10,
      cost = (a, b) -> -1,
    )
    # an infinite heuristic with a weight of 0 is still infinite
    res = astar(neighbours, 0, 5; heuristic = (a, b) -> a > 5 ? Inf : 0.0, weight = 0)
    @test res.cost == 5
  end

  @testset "uninformed searches respect maxcost and maxdepth" begin
    rng = MersenneTwister(9)
    failures = Dict(f => 0 for f in (breadthfirst, depthfirst, iterative_deepening))
    for _ = 1:2000
      n = rand(rng, 2:7)
      # moves that cost 0 can make loops that don't cost anything
      moves =
        Dict((i, j) => rand(rng, 0:4) for i = 1:n, j = 1:n if i != j && rand(rng) < 0.35)
      neighbours(i) = [j for j = 1:n if haskey(moves, (i, j))]
      cost(i, j) = moves[i, j]
      maxcost = rand(rng, (Inf, 0:8...))
      maxdepth = rand(rng, (Inf, typemax(Int), 0:6...))
      # lowest cost to reach each state with a number of steps
      lowest = [i == 1 ? 0.0 : Inf for i = 1:n]
      steps = nothing
      for step = 0:min(maxdepth, n * n)
        if lowest[n] <= maxcost && isfinite(lowest[n])
          steps = step
          break
        end
        lowest = [
          minimum((lowest[i] + c for ((i, k), c) in moves if k == j); init = Inf) for
          j = 1:n
        ]
      end
      for search in keys(failures)
        # the timeout only avoids blocking the tests in case of regressions
        res = search(neighbours, 1, n; cost, maxcost, maxdepth, timeout = 30)
        right = if isnothing(steps)
          res.status == :nopath
        else
          res.status == :success &&
            res.cost == sum(cost.(res.path[1:(end - 1)], res.path[2:end]); init = 0) &&
            res.cost <= maxcost &&
            length(res.path) - 1 <= maxdepth &&
            (search === depthfirst || length(res.path) - 1 == steps)
        end
        failures[search] += !right
      end
    end
    @test all(iszero, values(failures))
  end

  @testset "states with an infinite heuristic are ignored" begin
    # the negative numbers are an infinite dead end
    neighbours(n) = n < 0 ? [n - 1] : n < 3 ? [n - 1, n + 1] : Int[]
    heuristic(n, goal) = n < 0 ? Inf : 0
    timeout = 30.0
    for search in variants
      extra = search === bidirectional_astar ? (; predecessors = n -> Int[]) : (;)
      # it can't be reached: the search ends after the states from 0 to 3
      res = search(neighbours, 0, 99; heuristic, timeout, extra...)
      @test res.status == :nopath
      # the start is always expanded
      res = search(n -> [n + 1], 0, 2; heuristic = (a, b) -> a == 0 ? Inf : 0, timeout)
      @test search === bidirectional_astar || res.path == 0:2
    end
  end

  @testset "the searches can be swapped" begin
    line(n) = [n - 1, n + 1]
    for search in (variants..., breadthfirst, iterative_deepening)
      # the neighbours are converted to the type of the start
      res = search(n -> [n - 1.0, n + 1.0], 0, 3)
      @test res.path == 0:3
      @test res.path isa Vector{Int}
      @test search(line, 0, 3; isgoal = ==).path == 0:3
    end
    @test_throws ArgumentError bidirectional_astar(line, 0, 3; isgoal = >)
    for search in (depthfirst, breadthfirst, iterative_deepening)
      @test search(n -> n < 5 ? [n + 1] : Int[], 0, 3; maxdepth = Inf).path == 0:3
      @test search(line, 0, 3; maxdepth = 3) isa AStarResult{Int, Int}
    end
    # the old name of the type
    @test UninformedSearchResult === AStarResult
  end
end
