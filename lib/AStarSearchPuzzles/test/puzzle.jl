# A puzzle defined outside of the package: from 0 to `last` with steps of 1 or 2, that cost 1 and 3
struct Steps <: Puzzle
  last::Int
end

AStarSearchPuzzles.start(::Steps) = 0
AStarSearchPuzzles.goal(puzzle::Steps) = puzzle.last
AStarSearchPuzzles.neighbours(puzzle::Steps, n) = [n + 1, n + 2]
AStarSearchPuzzles.predecessors(::Steps, n) = [n - 1, n - 2]
AStarSearchPuzzles.heuristic(::Steps) = (n, goal) -> max(goal - n, 0)
AStarSearchPuzzles.options(::Steps) = (; cost = (a, b) -> b - a == 1 ? 1 : 3)
AStarSearchPuzzles.moves(::Steps, path) = diff(path)

@testset "Interface" begin
  puzzle = Steps(4)

  @testset "The arguments replace the ones of the puzzle" begin
    res = solve(puzzle)
    @test (res.status, res.cost) == (:success, 4)
    @test moves(puzzle, res.path) == [1, 1, 1, 1]
    @test solve(puzzle; cost = (a, b) -> 1, heuristic = defaultheuristic).cost == 2
    @test solve(puzzle; isgoal = (n, goal) -> n == 3).cost == 3
  end

  @testset "The other arguments go to the algorithm" begin
    for algorithm in (idastar, anytime_astar, memory_bounded_astar, breadthfirst)
      @test solve(puzzle, algorithm; timeout = 10).status == :success
    end
    @test solve(puzzle; maxcost = 3).status == :nopath
    # the steps can't be undone
    @test solve(puzzle, bidirectional_astar).path == 0:4
    res = solve(puzzle, bidirectional_astar; predecessors = n -> Int[], isgoal = ==)
    @test res.status == :nopath
    @test solve(puzzle, memory_bounded_astar; maxstates = 2).cost == 4
    # only the ones that it knows
    @test_throws MethodError solve(puzzle, astar; maxstates = 2)
  end

  @testset "No type piracy" begin
    @test solve === CommonSolve.solve
    # the states are often plain numbers, so there are methods only for the types of the puzzles
    own = methods(solve, AStarSearchPuzzles)
    @test !isempty(own)
    @test all(method -> fieldtype(method.sig, 2) <: Puzzle, own)
  end

  @testset "Display" begin
    # by default the states are displayed as any other value
    @test repr("text/plain", puzzle) == "Steps:\n0"
    @test shown(puzzle, 3) == "3"
    # without an io it prints a whole line
    printed = mktemp() do _, io
      redirect_stdout(() -> showstate(puzzle, 3), io)
      seekstart(io)
      return read(io, String)
    end
    @test printed == "3\n"
  end

  @testset "Slow values are made once" begin
    count = Ref(0)
    once = AStarSearchPuzzles.Once(() -> count[] += 1)
    @test count[] == 0
    # also when more threads need it at the same time, and only the first one says it
    results = @test_logs (:info, r"databases") fetch.([Threads.@spawn(once()) for _ = 1:10])
    @test results == fill(1, 10)
  end

  @testset "Precompiled searches" begin
    solutions = AStarSearchPuzzles.solvesmall()
    @test length(solutions[2]) == 3 # two discs
    @test ["R"] in solutions        # Sokoban
    @test all(solution -> solution isa Vector, solutions)
  end
end
