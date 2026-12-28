@testset "IDA*" begin
  matrix_neighbours(weights) = i -> findall(>(0), weights[i, :])

  # every table size must return the same costs: disabled, with many collisions, default
  tablesizes = (0, 3, 2^16)

  @testset "random weighted graphs, optimal cost" begin
    rng = MersenneTwister(3)
    failures = 0
    for _ = 1:1000
      n = 8
      weights = [rand(rng) < 0.35 ? rand(rng, 1:9) : 0 for _ = 1:n, _ = 1:n]
      neighbours = matrix_neighbours(weights)
      cost(a, b) = weights[a, b]
      # best costs from every state to the goal, or nothing
      best = map(1:n) do i
        res = astar(neighbours, i, n; cost)
        return res.status == :success ? res.cost : nothing
      end
      # random underestimates, usually inconsistent
      h = [isnothing(b) ? rand(rng, 0:50) : rand(rng, 0:b) for b in best]
      for tablesize in tablesizes, heuristic in (defaultheuristic, (s, _) -> h[s])
        res = idastar(neighbours, 1, n; heuristic, cost, tablesize, timeout = 30.0)
        if isnothing(best[1])
          failures += res.status != :nopath
        else
          pathcost =
            sum((cost(a, b) for (a, b) in zip(res.path, res.path[2:end])); init = 0)
          failures += !(res.status == :success && res.cost == best[1] == pathcost)
          failures += res.path[1] != 1 || res.path[end] != n
        end
      end
    end
    @test failures == 0
  end

  @testset "the start is the goal" begin
    res = idastar(n -> [n + 1], 1, 1)
    @test res.status == :success
    @test res.path == [1]
    @test res.cost == 0
    @test res.closedsetsize == 0
    @test res.opensetsize == 0
  end

  @testset "ends when the goal is unreachable, even with loops that cost nothing" begin
    # the timeout only avoids blocking the tests in case of regressions
    loop(n) = [mod(n + 1, 5), mod(n - 1, 5)]
    for tablesize in tablesizes, cost in (defaultcost, (a, b) -> 0)
      res = idastar(loop, 0, -1; cost, tablesize, timeout = 30.0)
      @test res.status == :nopath
      @test res.path == [0]
      @test res.cost == 0
    end
  end

  @testset "deep paths don't overflow the stack" begin
    n = 20_000
    res = idastar(i -> i < n ? [i + 1] : Int[], 0, n; heuristic = (i, goal) -> goal - i)
    @test res.status == :success
    @test res.path == 0:n
  end

  @testset "neighbours are visited in order" begin
    # both paths cost 2
    graph = Dict(1 => [2, 3], 2 => [4], 3 => [4], 4 => Int[])
    expanded = Int[]
    function neighbours(i)
      push!(expanded, i)
      # any iterable is accepted
      return (j for j in graph[i])
    end
    res = idastar(neighbours, 1, 4; heuristic = (i, _) -> (2, 1, 1, 0)[i])
    @test res.path == [1, 2, 4]
    @test expanded == [1, 2]
    @test res.closedsetsize == 2
    @test res.opensetsize == 1
  end

  @testset "the table avoids expanding again the states reached from many paths" begin
    n = 6
    steps = CartesianIndex.([(-1, 0), (1, 0), (0, -1), (0, 1)])
    # the goal is surrounded by walls
    goal = CartesianIndex(n, n)
    walls = (CartesianIndex(n - 1, n), CartesianIndex(n, n - 1))
    neighbours(p) =
      [p + d for d in steps if all(1 .<= (p + d).I .<= n) && !((p + d) in walls)]
    manhattan(a, b) = sum(abs.((a - b).I))
    search(tablesize) = idastar(
      neighbours,
      CartesianIndex(1, 1),
      goal;
      heuristic = manhattan,
      maxcost = 2(n - 1),
      tablesize,
    )
    @test search(0).status == search(2^16).status == :nopath
    @test search(0).closedsetsize > 3 * search(2^16).closedsetsize
  end

  @testset "maxcost and timeout return the path to the best state" begin
    next(n) = [n + 1]
    distance(n, goal) = goal - n
    res = idastar(next, 0, 5; heuristic = distance, maxcost = 3)
    @test res.status == :nopath
    @test res.path == 0:3
    @test res.cost == 3
    @test idastar(next, 0, 5; heuristic = distance, maxcost = 5).status == :success

    res = idastar(next, 0, 5; heuristic = distance, timeout = 0)
    @test res.status == :timeout
    @test res.path == [0]
    @test res.cost == 0

    function slownext(n)
      n == 2 && sleep(0.2)
      return next(n)
    end
    res = idastar(slownext, 0, 1000; heuristic = distance, timeout = 0.2)
    @test res.status == :timeout
    @test res.path[1:3] == 0:2
    @test res.cost == length(res.path) - 1
  end

  @testset "infinite heuristics mark dead ends" begin
    expanded = Int[]
    function neighbours(n)
      push!(expanded, n)
      return n < 8 ? [2n, 2n + 1] : Int[]
    end
    # the goal is only reachable from 1 and 3
    heuristic(n, goal) = n in (1, 3, 7) ? 0.0 : Inf
    res = idastar(neighbours, 1, 7; heuristic)
    @test res.path == [1, 3, 7]
    @test !(2 in expanded)
    @test idastar(neighbours, 1, 7; heuristic = (n, _) -> Inf).status == :nopath
  end

  @testset "cost and heuristic of different types" begin
    next(n) = [n + 1]
    distance(n, goal) = goal - n
    @test idastar(next, 0, 3; cost = (a, b) -> 0.5).cost === 1.5
    @test idastar(next, 0, 3; heuristic = distance, cost = (a, b) -> 1.5).cost === 4.5
    # type unstable functions, where the wider type is only found during the search
    @test idastar(next, 0, 3; cost = (a, b) -> a < 2 ? 1 : 0.5).cost === 2.5
    @test idastar(next, 0, 3; heuristic = (n, goal) -> n < 2 ? 0 : 0.5).cost === 3.0
  end

  @testset "strings as hashes" begin
    res = idastar(n -> [n + 1, n - 1], 0, 4; hashfn = string)
    @test res.path == 0:4
  end
end
