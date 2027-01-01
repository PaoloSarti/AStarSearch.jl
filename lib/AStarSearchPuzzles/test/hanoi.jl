@testset "Tower of Hanoi with four pegs" begin
  using AStarSearchPuzzles.HanoiPuzzle:
    distances, firstpeg, groupsizes, hanoiheuristic, hanoimoves, lastpeg, peg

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
    for (small, largest) in ((3, 12), (5, 12), (2, 2), (1, 3))
      heuristic = hanoiheuristic(discs, small; largest)
      @test all(heuristic(s, goal) <= exact[s + 1] for s = firstpeg(discs):goal)
      @test all(
        heuristic(s, goal) <= 1 + heuristic(next, goal) for s = firstpeg(discs):goal for
        next in hanoimoves(s, discs)
      )
    end
  end

  @testset "The tables have a limited size" begin
    @test groupsizes(1, 0, 12) == [0, 1]
    @test groupsizes(6, 3, 12) == [3, 3]
    @test groupsizes(20, 8, 12) == [8, 12]
    @test groupsizes(32, 8, 12) == [8, 12, 12]
    # small tables, to not take too long. The last peg has all the bits
    heuristic = hanoiheuristic(32, 8; largest = 8)
    @test heuristic(lastpeg(32), lastpeg(32)) == 0
    @test heuristic(firstpeg(32), lastpeg(32)) == 4 * 33
  end

  @testset "Best paths" begin
    # known numbers of moves for 1, 2, 3... discs
    for (discs, best) in enumerate((1, 3, 5, 9, 13, 17, 25, 33))
      puzzle = Hanoi(discs)
      for search in (astar, anytime_astar, bidirectional_astar)
        res = solve(puzzle, search)
        @test res.status == :success
        @test res.cost == best
        @test all(b in hanoimoves(a, discs) for (a, b) in zip(res.path, res.path[2:end]))
        @test length(moves(puzzle, res.path)) == best
      end
      # the heuristic isn't necessary
      @test solve(puzzle, bidirectional_astar; heuristic = defaultheuristic).cost == best
      discs <= 6 && @test solve(puzzle, idastar).cost == best
    end
    @test 33 <= solve(Hanoi(8); weight = 2).cost <= 66
  end

  @testset "Puzzle" begin
    puzzle = Hanoi(2)
    # the small disc goes to one of the middle pegs, then on top of the other
    path = solve(puzzle).path
    first, second, third = moves(puzzle, path)
    @test first in (1 => 2, 1 => 3)
    @test (second, third) == (2 => 4, 1 => 4)
    @test moves(puzzle, path[1:1]) == []

    @test repr("text/plain", puzzle) == "Hanoi:\n1 | 2 1\n2 |\n3 |\n4 |"
    @test shown(puzzle, path[2]) in ("1 | 2\n2 | 1\n3 |\n4 |", "1 | 2\n2 |\n3 | 1\n4 |")

    @test_throws ArgumentError Hanoi(0)
    @test_throws ArgumentError Hanoi(33)
    @test AStarSearchPuzzles.goal(Hanoi(32)) == typemax(UInt64)
  end
end
