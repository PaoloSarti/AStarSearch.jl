# The example of the documentation. Its main part doesn't run when it's included.
module PancakeExample
include(joinpath(dirname(@__DIR__), "examples", "pancake.jl"))
end

@testset "Pancake sorting" begin
  using .PancakeExample: effort, flip, flips, flipsize, gaps, random_stack, sortedstack
  # the torus example has functions with the same names
  pack, unpack = PancakeExample.pack, PancakeExample.unpack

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
      start = random_stack(n; seed)
      goal = sortedstack(n)
      fewest = length(breadthfirst(flips, start, goal).path) - 1
      least = astar(flips, start, goal; cost = flipsize).cost
      for search in
          (astar, idastar, memory_bounded_astar, anytime_astar, bidirectional_astar)
        res = search(flips, start, goal; heuristic = gaps)
        @test res.status == :success
        @test res.cost == fewest == length(res.path) - 1

        res = search(flips, start, goal; heuristic = effort, cost = flipsize)
        @test res.status == :success
        @test res.cost ==
              least ==
              sum(flipsize(a, b) for (a, b) in zip(res.path, res.path[2:end]))
      end
    end
  end

  @testset "Weighted and anytime" begin
    start = pack([4, 7, 10, 2, 3, 5, 6, 9, 1, 8])
    goal = sortedstack(10)
    best = 51
    @test astar(flips, start, goal; heuristic = effort, cost = flipsize).cost == best
    weighted = astar(flips, start, goal; heuristic = effort, cost = flipsize, weight = 2)
    @test best <= weighted.cost <= 2best

    # much harder: a solution is found, even if there isn't enough time to be sure it's the best
    start = random_stack(15; seed = 1)
    goal = sortedstack(15)
    res =
      anytime_astar(flips, start, goal; heuristic = effort, cost = flipsize, timeout = 1)
    @test res.status == :success
    @test res.path[1] == start
    @test res.path[end] == goal
    @test 1 <= res.bound < Inf
  end
end
