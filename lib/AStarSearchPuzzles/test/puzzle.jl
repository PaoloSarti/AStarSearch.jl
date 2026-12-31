# A puzzle defined outside of the package: from 0 to `last` with steps of 1 or 2, that cost 1 and 3
struct Steps <: Puzzle
  last::Int
end

AStarSearchPuzzles.start(::Steps) = 0
AStarSearchPuzzles.goal(puzzle::Steps) = puzzle.last
AStarSearchPuzzles.neighbours(puzzle::Steps, n) = [n + 1, n + 2]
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

  @testset "Precompiled searches" begin
    hanoi, sokoban, puzzle15 = AStarSearchPuzzles.solvesmall()
    @test length(hanoi) == 3
    @test sokoban == ["R"]
    @test length(puzzle15) in (0, 2)
  end
end
