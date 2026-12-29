# The example of the documentation. Its main part doesn't run when it's included.
module Puzzle24Example
include(joinpath(dirname(@__DIR__), "examples", "24puzzle.jl"))
end

@testset "24 Puzzle" begin
  using .Puzzle24Example: ALLCELLS, CELLS, GOAL, GROUPS, MIRROREDCELL, TileHeuristic
  using .Puzzle24Example: expandregion, makepattern, maxregions, mirroredtile
  using .Puzzle24Example: random_board
  neighbours = Puzzle24Example.neighbours
  pack = Puzzle24Example.pack
  tile = Puzzle24Example.tile
  unpack = Puzzle24Example.unpack

  # smaller groups than the ones of the example, to make the databases in a short time
  groups = (
    (1, 2, 6, 7),
    (3, 4, 5, 10),
    (8, 9, 13, 14),
    (11, 12, 16, 17),
    (15, 19, 20, 24),
    (18, 21, 22, 23),
  )
  heuristic = TileHeuristic(groups)

  @testset "Moves" begin
    table = [
      1 2 3 4 5
      6 7 8 9 10
      11 12 0 13 14
      16 17 18 19 15
      21 22 23 24 20
    ]
    board = pack(table)
    @test unpack(board) == table
    @test unpack(GOAL) == permutedims(reshape([1:24; 0], 5, 5))
    function moved(row, col)
      t = copy(table)
      t[3, 3], t[row, col] = t[row, col], t[3, 3]
      return t
    end
    @test Set(unpack.(neighbours(board))) ==
          Set([moved(2, 3), moved(4, 3), moved(3, 2), moved(3, 4)])
    @test length(neighbours(GOAL)) == 2
  end

  @testset "Every group has different tiles" begin
    for g in (GROUPS, groups)
      @test sort(collect(Iterators.flatten(g))) == 1:24
    end
  end

  @testset "Regions of free cells" begin
    # the first cell is cut off by the tiles in the cells next to it
    cells = (1, 5)
    @test makepattern(cells, 0).region == 1
    @test count_ones(makepattern(cells, 24).region) == 22
    @test makepattern((7, 8), 24).region == ALLCELLS & ~UInt32(1 << 7 | 1 << 8)
    # the most regions, among all the ways to choose the cells
    function regions(n)
      most = 0
      for set = UInt32(0):ALLCELLS
        count_ones(set) == n || continue
        free = ALLCELLS & ~set
        found = 0
        while free != 0
          free &= ~expandregion(free & -free, free)
          found += 1
        end
        most = max(most, found)
      end
      return most
    end
    @test all(regions(n) <= maxregions(n) for n = 1:6)
  end

  @testset "The heuristic is optimistic" begin
    # breadth first search from the goal: the depth is the exact number of moves
    seen = Set([GOAL])
    layer = [GOAL]
    @test heuristic(GOAL, GOAL) == 0
    optimistic = true
    for depth = 1:14
      next = empty(layer)
      for board in layer, neighbour in neighbours(board)
        neighbour in seen && continue
        push!(seen, neighbour)
        push!(next, neighbour)
        optimistic &= heuristic(neighbour, GOAL) <= depth
      end
      layer = next
    end
    @test optimistic
    @test length(seen) > 10_000
  end

  @testset "The heuristic is consistent and at least as strong as the distances" begin
    distances(board) = sum(0:(CELLS - 1)) do cell
      t = tile(board, cell)
      return t == 0 ? 0 : sum(abs.(divrem(cell, 5) .- divrem(t - 1, 5)))
    end
    # swap rows and columns, and the tiles accordingly
    mirrored(board) =
      pack(permutedims(map(t -> t == 0 ? 0 : mirroredtile(t), unpack(board))))
    rng = MersenneTwister(1)
    consistent = stronger = symmetric = true
    for _ = 1:5_000
      board = pack(reshape(shuffle(rng, 0:24), 5, 5))
      estimate = heuristic(board, GOAL)
      stronger &= estimate >= distances(board)
      symmetric &= estimate == heuristic(mirrored(board), GOAL)
      consistent &=
        all(abs(estimate - heuristic(next, GOAL)) <= 1 for next in neighbours(board))
    end
    @test consistent
    @test stronger
    @test symmetric
    @inferred heuristic(GOAL, GOAL)
  end

  @testset "Random boards" begin
    @test random_board(0) == GOAL
    @test random_board(1) in neighbours(GOAL)
    # an even number of moves, and the last one is never undone
    @test random_board(2; seed = 1) != GOAL
    @test random_board(50; seed = 1) == random_board(50; seed = 1)
  end

  @testset "Best paths" begin
    # best costs also found with larger groups
    bounded(args...; kwargs...) =
      memory_bounded_astar(args...; maxstates = 10_000, kwargs...)
    # fixed boards, because the random numbers change with the version of Julia
    boards = [
      46 => [
        11 6 12 3 9
        16 1 2 14 4
        0 7 8 10 5
        21 17 13 20 18
        22 23 24 19 15
      ],
      48 => [
        1 3 5 10 15
        6 8 4 0 9
        7 18 11 13 20
        17 2 21 14 19
        16 12 22 23 24
      ],
      56 => [
        0 6 3 14 9
        11 1 12 10 4
        16 21 8 2 5
        22 7 13 20 18
        23 17 24 19 15
      ],
    ]
    for (cost, table) in boards, search in (astar, idastar, bounded, anytime_astar)
      start = pack(table)
      res = search(neighbours, start, GOAL; heuristic)
      @test res.status == :success
      @test res.cost == cost
      @test length(res.path) == cost + 1
      @test all(b in neighbours(a) for (a, b) in zip(res.path, res.path[2:end]))
    end
  end
end
