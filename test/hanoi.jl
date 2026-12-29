# The example of the documentation. Its main part doesn't run when it's included.
module HanoiExample
include(joinpath(dirname(@__DIR__), "examples", "hanoi.jl"))
end

@testset "Tower of Hanoi with four pegs" begin
  using .HanoiExample:
    distances, firstpeg, hanoiheuristic, hanoimoves, lastpeg, peg, solvehanoi

  @testset "Moves" begin
    # only the smallest disc can be moved from the initial tower
    start = firstpeg(3)
    @test [peg(s, 1) for s in hanoimoves(start, 3)] == [1, 2, 3]
    @test all(peg(s, 2) == peg(s, 3) == 0 for s in hanoimoves(start, 3))
    # the second one can't go on top of the first
    next = hanoimoves(start, 3)[1]
    @test [peg(s, 2) for s in hanoimoves(next, 3) if peg(s, 1) == 1] == [2, 3]
    @test all(peg(lastpeg(3), disc) == 3 for disc = 1:3)
  end

  @testset "The heuristic is optimistic and consistent" begin
    discs = 6
    goal = lastpeg(discs)
    exact = distances(discs)
    for small in (3, 5)
      heuristic = hanoiheuristic(discs, small)
      @test all(heuristic(s, goal) <= exact[s + 1] for s = firstpeg(discs):goal)
      @test all(
        heuristic(s, goal) <= 1 + heuristic(next, goal) for s = firstpeg(discs):goal for
        next in hanoimoves(s, discs)
      )
    end
  end

  @testset "Best paths" begin
    # known numbers of moves for 1, 2, 3... discs
    for (discs, moves) in enumerate((1, 3, 5, 9, 13, 17, 25, 33))
      discs == 1 && continue
      for search in (astar, anytime_astar, bidirectional_astar)
        res = solvehanoi(discs; search)
        @test res.status == :success
        @test res.cost == moves
        @test all(b in hanoimoves(a, discs) for (a, b) in zip(res.path, res.path[2:end]))
      end
      # the heuristic isn't necessary
      @test solvehanoi(discs; search = bidirectional_astar, heuristic = defaultheuristic).cost ==
            moves
      discs <= 6 && @test solvehanoi(discs; search = idastar).cost == moves
    end
    @test 33 <= solvehanoi(8; weight = 2).cost <= 66
  end
end
