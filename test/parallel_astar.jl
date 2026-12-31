# all the states with the same number belong to the same task
struct TaskState
  value::Int
  number::Int
end
TaskState(value) = TaskState(value, 1)
Base.hash(s::TaskState, h::UInt) = hash(s.number, h)

# the low bits of the hash are always 0
struct WeakHash
  value::Int
end
Base.hash(s::WeakHash, ::UInt) = UInt(s.value) << 32

@testset "parallel A*" begin
  # lets the other tasks run, even if the tests run with only one thread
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

  @testset "random weighted graphs, cost within the weight" begin
    rng = MersenneTwister(6)
    failures = 0
    for i = 1:300
      n = 8
      weights = [rand(rng) < 0.35 ? rand(rng, 1:9) : 0 for _ = 1:n, _ = 1:n]
      neighbours = i -> findall(>(0), weights[i, :])
      if isodd(i)
        neighbours = paused(neighbours)
      end
      cost(a, b) = weights[a, b]
      best = map(1:n) do i
        res = astar(neighbours, i, n; cost)
        return res.status == :success ? res.cost : nothing
      end
      # random underestimates, usually inconsistent
      h = [isnothing(b) ? rand(rng, 0:50) : rand(rng, 0:b) for b in best]
      for ntasks in (1, 2, 5),
        weight in (1, 1.5, 4),
        reopen_closedset in (false, true),
        heuristic in (defaultheuristic, (s, _) -> h[s])

        res = parallel_astar(
          neighbours,
          1,
          n;
          heuristic,
          cost,
          weight,
          reopen_closedset,
          ntasks,
          timeout = 30.0,
        )
        if isnothing(best[1])
          failures += res.status != :nopath
        else
          pathcost =
            sum((cost(a, b) for (a, b) in zip(res.path, res.path[2:end])); init = 0)
          failures += res.status != :success || res.cost != pathcost
          failures += !(best[1] <= res.cost <= weight * best[1])
          failures += res.path[1] != 1 || res.path[end] != n
        end
        failures += res.closedsetsize > n || res.opensetsize > n
      end
    end
    @test failures == 0
  end

  @testset "15 puzzle" begin
    goal = PackedBoard.pack([1 2 3 4; 5 6 7 8; 9 10 11 12; 13 14 15 0])
    rng = MersenneTwister(3)
    heuristic = PackedBoard.linearconflict
    for _ = 1:5
      board = goal
      for _ = 1:150
        board = rand(rng, PackedBoard.neighbours(board))
      end
      best = astar(PackedBoard.neighbours, board, goal; heuristic)
      for ntasks in (1, 2, 8)
        res = parallel_astar(PackedBoard.neighbours, board, goal; heuristic, ntasks)
        @test res.status == :success
        @test res.cost == best.cost == length(res.path) - 1
        @test res.path[1] == board && res.path[end] == goal
        @test all(
          b in PackedBoard.neighbours(a) for (a, b) in zip(res.path, res.path[2:end])
        )
      end
    end
  end

  @testset "the tasks split the states" begin
    expanded = Dict{Task, Vector{Int}}()
    expanded_lock = ReentrantLock()
    function neighbours(n)
      @lock expanded_lock push!(get!(expanded, current_task(), Int[]), n)
      yield()
      return [m for m in (n - 1, n + 1, 2n) if 1 <= m <= 4000]
    end
    res = parallel_astar(neighbours, 1, 0; ntasks = 4)
    @test res.status == :nopath
    @test res.closedsetsize == 4000
    @test res.opensetsize == 0
    @test length(expanded) == 4
    # always the same task for each state, and about as many for each task
    @test sum(length ∘ unique, values(expanded)) == 4000
    @test all(states -> 800 < length(unique(states)) < 1200, values(expanded))
  end

  @testset "hash functions that aren't good" begin
    next(s::T) where {T} = [T(m) for m in (s.value - 1, s.value + 1, 2s.value) if m > 0]
    owner(s) = AStarSearch._owner(s, 4)
    @test length(unique(owner.(TaskState.(1:100)))) == 1
    @test extrema(count(==(i), owner.(WeakHash.(1:1000))) for i = 1:4) >= (200, 200)
    for T in (TaskState, WeakHash)
      res = parallel_astar(next, T(1), T(50); ntasks = 4)
      @test res.status == :success
      @test res.cost == 7
    end
  end

  @testset "the start is the goal" begin
    res = parallel_astar(n -> [n + 1], 1, 1; ntasks = 4)
    @test res.status == :success
    @test res.path == [1]
    @test res.cost == 0
    @test res.closedsetsize == 0
    @test res.opensetsize == 0
  end

  @testset "maxcost and timeout return the path to the best state" begin
    next(n) = [n + 1]
    distance(n, goal) = goal - n
    res = parallel_astar(next, 0, 5; heuristic = distance, maxcost = 3, ntasks = 4)
    @test res.status == :nopath
    @test res.path == 0:3
    @test res.cost == 3

    res = parallel_astar(next, 0, 5; heuristic = distance, timeout = 0, ntasks = 4)
    @test res.status == :timeout
    @test res.path == [0]
    @test res.cost == 0

    function slownext(n)
      n == 2 && busywait(0.2)
      return next(n)
    end
    # the timeout includes compiling the search the first time
    parallel_astar(slownext, 0, 3; heuristic = distance, timeout = 60.0, ntasks = 4)
    res = parallel_astar(slownext, 0, 1000; heuristic = distance, timeout = 0.2, ntasks = 4)
    @test res.status == :timeout
    @test res.path[1:3] == 0:2
    @test res.cost == length(res.path) - 1
  end

  @testset "a task can't keep a thread forever" begin
    # The states of the first task never end, and only the second one can reach the goal
    first, second = [findfirst(i -> AStarSearch._owner(i, 2) == task, 1:100) for task = 1:2]
    function neighbours(s)
      s.value == 0 && return [TaskState(1, first), TaskState(-1, second)]
      s.value == -1 && return [TaskState(-2, second)]
      return [TaskState(s.value + 1, first)]
    end
    # if there is only one thread, the tasks have to share it
    res = parallel_astar(
      neighbours,
      TaskState(0, first),
      TaskState(-2, second);
      cost = (a, b) -> b.value == -2 ? 1000 : 1,
      ntasks = 2,
      timeout = 60,
    )
    @test res.status == :success
    @test res.cost == 1001
  end

  @testset "a task doesn't wait for the ones that are busy" begin
    # The first task sends states to the second one, that is busy with a slow one, three times.
    # Then it has nothing else to do
    first, second = [findfirst(i -> AStarSearch._owner(i, 2) == task, 1:100) for task = 1:2]
    expanded = Set{Int}()
    expanded_lock = ReentrantLock()
    function neighbours(s)
      @lock expanded_lock push!(expanded, s.value)
      s.number == second && s.value == 1 && busywait(0.5)
      s.number == second && return TaskState[]
      busywait(0.05)
      return [TaskState(s.value + i, i == 1 ? first : second) for i = 1:2 if s.value < 6]
    end
    res = parallel_astar(neighbours, TaskState(-1, first), TaskState(0, 0); ntasks = 2)
    @test res.status == :nopath
    # every state is still expanded: from -1 to 6 for the first task, from 1 to 7 for the other one
    @test expanded == Set(-1:7)
    @test res.closedsetsize == 15
  end

  @testset "the memory of the received messages is released" begin
    TBatch = AStarSearch.ParallelAStarBatch{Int, Int, Int}
    pool = AStarSearch.ParallelAStarPool{TBatch, Int}(2)
    TNodes = Vector{AStarSearch.ParallelAStarNode{Int, Int}}
    TWorker =
      AStarSearch.ParallelAStarWorker{Int, Int, Int, AStarSearch.CompactIndex, TNodes}
    worker = TWorker(1, 2, nothing)
    count = 10 * AStarSearch.MAXSPARE
    for n = 1:count
      batch = TBatch()
      push!(batch.messages, AStarSearch.ParallelAStarMessage(n, n, 0, 0))
      push!(pool.beds[1].batches, batch)
    end
    @atomic pool.beds[1].full = true
    limits = AStarSearch.CostLimits(Inf, Inf)
    AStarSearch._receive!(pool, worker, (0, (n, goal) -> 0, 1, limits, false))
    @test worker.opensetsize == count
    @test isempty(worker.waiting)
    @test length(worker.spare) == AStarSearch.MAXSPARE
    @test all(batch -> isempty(batch.messages), worker.spare)
  end

  @testset "without the closed set" begin
    # only paths that don't have loops
    next(n) = [n + 1, n + 2]
    res = parallel_astar(next, 0, 15; maxcost = 8, enable_closedset = false, ntasks = 3)
    @test res.status == :success
    @test res.cost == 8
    @test res.closedsetsize == 0
  end

  @testset "cost and heuristic of different types" begin
    next(n) = [n + 1]
    search(; kwargs...) = parallel_astar(paused(next), 0, 3; ntasks = 3, kwargs...)
    @test search(cost = (a, b) -> 0.5).cost === 1.5
    @test search(weight = 1.5).cost === 3.0
    # type unstable functions, where the wider type is only found during the search
    for ntasks in (1, 3)
      @test search(; cost = (a, b) -> a < 2 ? 1 : 0.5, ntasks).cost === 2.5
      @test search(; heuristic = (n, goal) -> n < 2 ? 0 : 0.5, ntasks).cost === 3.0
    end
    @test search(cost = (a, b) -> big(1)).cost == big(3)
    # the task that finds the wider type isn't the one that generated the state
    owner(n) = AStarSearch._owner(n, 2)
    n = findfirst(n -> owner(n) != owner(n + 1), 1:1000)
    res = parallel_astar(next, n, n + 2; heuristic = (m, _) -> m == n ? 0 : 0.5, ntasks = 2)
    @test res.cost === 2.0
  end

  @testset "errors in the functions of the problem end the search" begin
    # The search never ends if the other tasks aren't stopped
    function neighbours(n)
      yield()
      n == 100 && error("wrong state")
      return [n + 1, n + 2]
    end
    err = try
      parallel_astar(neighbours, 0, -1; ntasks = 4, timeout = 60)
    catch err
      err
    end
    @test err isa TaskFailedException
    @test err.task.result == ErrorException("wrong state")
  end

  @testset "at least one task" begin
    @test_throws ArgumentError parallel_astar(n -> [n + 1], 1, 1; ntasks = 0)
  end
end
