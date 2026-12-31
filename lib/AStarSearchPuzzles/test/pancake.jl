@testset "Pancake sorting" begin
  using AStarSearchPuzzles.PancakePuzzle: effort, flip, flips, flipsize, gaps, sortedstack
  # other puzzles have functions with the same names
  pack, unpack =
    AStarSearchPuzzles.PancakePuzzle.pack, AStarSearchPuzzles.PancakePuzzle.unpack

  @testset "Moves" begin
    sizes = [3, 1, 5, 2, 4]
    stack = pack(sizes)
    @test unpack(stack) == sizes
    @test unpack(sortedstack(15)) == 1:15
    for count = 2:5
      next = flip(stack, count)
      @test unpack(next) == [reverse(sizes[1:count]); sizes[(count + 1):end]]
      @test flip(next, count) == stack
      @test flipsize(stack, next) == count
      @test next in flips(stack)
    end
    @test length(flips(stack)) == 4
    # the whole stack, when all the bits are used
    full = pack([15; 1:14])
    @test unpack(flip(full, 15)) == [14:-1:1; 15]
  end

  @testset "The heuristics are optimistic and consistent" begin
    n = 7
    goal = sortedstack(n)
    # the moves can be done backwards with the same cost: a search from the goal that never ends
    # visits all the stacks
    all_stacks = Set([goal])
    queue = [goal]
    for stack in queue, next in flips(stack)
      next in all_stacks && continue
      push!(all_stacks, next)
      push!(queue, next)
    end
    @test length(all_stacks) == factorial(n)
    for (heuristic, cost) in ((gaps, (a, b) -> 1), (effort, flipsize))
      # consistent and 0 in the goal, so it is also optimistic
      @test heuristic(goal, goal) == 0
      @test all(
        heuristic(stack, goal) <= cost(stack, next) + heuristic(next, goal) for
        stack in all_stacks for next in flips(stack)
      )
    end
  end

  @testset "Best paths" begin
    for n in (6, 8), seed = 1:3
      few = Pancakes(n; rng = MersenneTwister(seed))
      light = Pancakes(n; effort = true, rng = MersenneTwister(seed))
      @test few.stack == light.stack
      fewest = solve(few, breadthfirst).cost
      least = solve(light; heuristic = defaultheuristic).cost
      for search in
          (astar, idastar, memory_bounded_astar, anytime_astar, bidirectional_astar)
        res = solve(few, search)
        @test res.status == :success
        @test res.cost == fewest == length(moves(few, res.path))

        res = solve(light, search)
        @test res.status == :success
        @test res.cost == least == sum(moves(light, res.path))
      end
    end
  end

  @testset "Weighted and anytime" begin
    puzzle = Pancakes([4, 7, 10, 2, 3, 5, 6, 9, 1, 8]; effort = true)
    best = 51
    @test solve(puzzle).cost == best
    @test best <= solve(puzzle; weight = 2).cost <= 2best

    # much harder: a solution is found, even if there isn't enough time to be sure it's the best
    puzzle = Pancakes(15; effort = true, rng = MersenneTwister(1))
    res = solve(puzzle, anytime_astar; timeout = 1)
    @test res.status == :success
    @test res.path[1] == puzzle.stack
    @test res.path[end] == sortedstack(15)
    @test 1 <= res.bound < Inf
  end

  @testset "Puzzle" begin
    puzzle = Pancakes([3, 1, 2])
    @test moves(puzzle, solve(puzzle).path) == [3, 2]
    @test repr("text/plain", puzzle) == "Pancakes:\n 3 =====\n 1   =\n 2  ==="
    @test solve(Pancakes(1)).cost == 0
    for sizes in ([], [1, 1], [0, 1], 1:16)
      @test_throws ArgumentError Pancakes(sizes)
    end
  end
end
