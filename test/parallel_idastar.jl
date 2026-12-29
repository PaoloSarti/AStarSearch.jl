@testset "parallel IDA*" begin
  # A task doesn't leave its thread while it is searching: these pauses let the other ones start
  # and take a part of the search, even if the tests run with only one thread
  function paused(f)
    return function (args...)
      yield()
      return f(args...)
    end
  end

  function busywait(seconds)
    start = time()
    while time() - start < seconds
      yield()
    end
    return nothing
  end

  @testset "random weighted graphs, optimal cost" begin
    rng = MersenneTwister(5)
    failures = 0
    for _ = 1:150
      n = 8
      weights = [rand(rng) < 0.35 ? rand(rng, 1:9) : 0 for _ = 1:n, _ = 1:n]
      neighbours = paused(i -> findall(>(0), weights[i, :]))
      cost(a, b) = weights[a, b]
      best = map(1:n) do i
        res = astar(neighbours, i, n; cost)
        return res.status == :success ? res.cost : nothing
      end
      # random underestimates, usually inconsistent
      h = [isnothing(b) ? rand(rng, 0:50) : rand(rng, 0:b) for b in best]
      for tablesize in (0, 3, 2^16),
        ntasks in (1, 4),
        heuristic in (defaultheuristic, (s, _) -> h[s])

        res = parallel_idastar(
          neighbours,
          1,
          n;
          heuristic,
          cost,
          tablesize,
          ntasks,
          timeout = 30.0,
        )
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

  @testset "the tasks split the states without losing or repeating any" begin
    # A tree with 2^14 - 1 states and no goal. Every level needs one more iteration
    tree(n) = n < 2^13 ? [2n, 2n + 1] : Int[]
    expected = idastar(tree, 1, 0; heuristic = (n, _) -> 0, tablesize = 0)
    tasks = Set{Task}()
    tasks_lock = ReentrantLock()
    # some subtrees are much larger than the others
    lopsided(n) = n % 8 == 7 ? Int[] : tree(n)
    function recorded(n)
      @lock tasks_lock push!(tasks, current_task())
      n % 16 == 0 && yield()
      return tree(n)
    end
    res = parallel_idastar(recorded, 1, 0; tablesize = 0, ntasks = 4)
    @test res.status == expected.status == :nopath
    @test res.closedsetsize == expected.closedsetsize
    @test res.opensetsize == 0
    # each iteration has new tasks, so there are more than one for each of them
    @test length(tasks) > 14

    res = parallel_idastar(paused(lopsided), 1, 0; tablesize = 0, ntasks = 3)
    @test res.closedsetsize == idastar(lopsided, 1, 0; tablesize = 0).closedsetsize
  end

  @testset "15 puzzle" begin
    board = PackedBoard.pack([5 1 3 4; 2 0 7 8; 9 6 10 12; 13 14 11 15])
    goal = PackedBoard.pack([1 2 3 4; 5 6 7 8; 9 10 11 12; 13 14 15 0])
    heuristic = PackedBoard.linearconflict
    best = astar(PackedBoard.neighbours, board, goal; heuristic)
    @test best.status == :success
    for ntasks in (1, 2, 8)
      res = parallel_idastar(PackedBoard.neighbours, board, goal; heuristic, ntasks)
      @test res.status == :success
      @test res.cost == best.cost == length(res.path) - 1
      @test all(b in PackedBoard.neighbours(a) for (a, b) in zip(res.path, res.path[2:end]))
    end
  end

  @testset "the start is the goal" begin
    res = parallel_idastar(n -> [n + 1], 1, 1; ntasks = 4)
    @test res.status == :success
    @test res.path == [1]
    @test res.cost == 0
    @test res.closedsetsize == 0
    @test res.opensetsize == 0
  end

  @testset "maxcost and timeout return the path to the best state" begin
    next(n) = [n + 1]
    distance(n, goal) = goal - n
    res = parallel_idastar(next, 0, 5; heuristic = distance, maxcost = 3, ntasks = 4)
    @test res.status == :nopath
    @test res.path == 0:3
    @test res.cost == 3

    res = parallel_idastar(next, 0, 5; heuristic = distance, timeout = 0, ntasks = 4)
    @test res.status == :timeout
    @test res.path == [0]
    @test res.cost == 0

    function slownext(n)
      n == 2 && busywait(0.2)
      return next(n)
    end
    # the timeout includes compiling the search the first time
    parallel_idastar(slownext, 0, 3; heuristic = distance, timeout = 60.0, ntasks = 4)
    res =
      parallel_idastar(slownext, 0, 1000; heuristic = distance, timeout = 0.2, ntasks = 4)
    @test res.status == :timeout
    @test res.path[1:3] == 0:2
    @test res.cost == length(res.path) - 1
  end

  @testset "a goal found by a task stops the others" begin
    # The tree of 2 never ends, the goal is in the one of 3: only another task can reach it
    function neighbours(n)
      busywait(1e-4)
      return n == 1 ? [2, 3] : n == 3 ? [-1] : [2n]
    end
    res =
      parallel_idastar(neighbours, big(1), -1; cost = (a, b) -> 0, ntasks = 2, timeout = 60)
    @test res.status == :success
    @test res.path == [1, 3, -1]
    # the states that were still to be expanded are counted
    @test res.opensetsize <= 1
  end

  @testset "cost and heuristic of different types" begin
    next(n) = [n + 1]
    search(; kwargs...) = parallel_idastar(paused(next), 0, 3; ntasks = 3, kwargs...)
    @test search(cost = (a, b) -> 0.5).cost === 1.5
    # type unstable functions, where the wider type is only found during the search
    @test search(cost = (a, b) -> a < 2 ? 1 : 0.5).cost === 2.5
    @test search(heuristic = (n, goal) -> n < 2 ? 0 : 0.5).cost === 3.0
  end

  @testset "errors in the functions of the problem end the search" begin
    # The error is in the tree of 3, while the one of 2 never ends
    function neighbours(n)
      busywait(1e-4)
      n == 3 && error("wrong state")
      return n == 1 ? [2, 3] : [2n]
    end
    err = try
      parallel_idastar(neighbours, big(1), 0; cost = (a, b) -> 0, ntasks = 2, timeout = 60)
    catch err
      err
    end
    @test err isa TaskFailedException
    @test err.task.result == ErrorException("wrong state")
  end

  @testset "at least one task" begin
    @test_throws ArgumentError parallel_idastar(n -> [n + 1], 1, 1; ntasks = 0)
  end
end
