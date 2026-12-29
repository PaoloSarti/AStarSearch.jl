# The example of the documentation. Its main part doesn't run when it's included.
module RubikExample
include(joinpath(dirname(@__DIR__), "examples", "rubik.jl"))
end

@testset "Rubik's Cube" begin
  using .RubikExample: CORNERS, CORNERTURNS, EDGES, SOLVED, TURNNAMES
  using .RubikExample: Cube, CubeHeuristic, describe, relative, scramble, turn
  neighbours = RubikExample.neighbours
  apply = RubikExample.apply
  place = RubikExample.place

  # smaller groups than the ones of the example, to make the databases in a short time
  heuristic = CubeHeuristic(4, 4)

  # how many times the same turns are needed to go back to the solved cube
  function order(turns)
    cube = apply(SOLVED, turns)
    n = 1
    while cube != SOLVED
      cube = apply(cube, turns)
      n += 1
    end
    return n
  end

  @testset "Turns" begin
    @test length(CORNERS) == length(EDGES) == 24
    @test all(order(name) == (endswith(name, "2") ? 2 : 4) for name in TURNNAMES)
    @test all(apply(apply(SOLVED, "$f"), "$(f)2") == apply(SOLVED, "$f'") for f in "RLUDFB")
    # known sequences
    @test order("R U") == 105
    @test order("R U R' U'") == 6
    @test order("R U R' U' R' F R2 U' R' U' R U R' F'") == 2
    @test order("R L'") == 4
    # clockwise from outside: the right face brings what is in front to the top, then to the back
    front = findfirst(==(((1, 1, 1), (0, 0, 1))), CORNERS)
    r = findfirst(==("R"), TURNNAMES)
    @test CORNERS[CORNERTURNS[front, r] + 1] == ((1, 1, -1), (0, 1, 0))
  end

  @testset "Superflip" begin
    # every corner is solved, every edge is in its place but flipped
    cube = apply(SOLVED, "U R2 F B R B2 R U2 L B2 R U' D' R2 F R' L B2 U2 F2")
    @test cube.corners == SOLVED.corners
    @test [place(cube.edges, i) for i = 1:12] == 1:2:23
  end

  @testset "The databases have all the patterns" begin
    for database in (heuristic.corners, heuristic.firstedges, heuristic.lastedges)
      @test maximum(database.costs) < typemax(UInt8)
    end
    @test length(heuristic.corners.costs) == 8 * 7 * 6 * 5 * 3^4
    @test length(heuristic.firstedges.costs) == 12 * 11 * 10 * 9 * 2^4
  end

  @testset "Cubes compared with another one" begin
    a = apply(SOLVED, scramble(30; seed = 1))
    b = apply(SOLVED, scramble(30; seed = 2))
    @test relative(a, SOLVED) == a
    @test relative(a, a) == SOLVED
    # the same turns go from the relative cube to the solved one
    @test all(
      relative(turn(a, t), b) == turn(relative(a, b), t) for t in eachindex(TURNNAMES)
    )
    @test all(heuristic(next, a) <= 1 for next in neighbours(a))
  end

  @testset "The heuristic is optimistic" begin
    # breadth first search from the solved cube: the depth is the exact number of turns
    seen = Set([SOLVED])
    layer = [SOLVED]
    sizes = Int[]
    @test heuristic(SOLVED, SOLVED) == 0
    optimistic = true
    for depth = 1:4
      next = empty(layer)
      for cube in layer, neighbour in neighbours(cube)
        neighbour in seen && continue
        push!(seen, neighbour)
        push!(next, neighbour)
        optimistic &= heuristic(neighbour, SOLVED) <= depth
      end
      push!(sizes, length(next))
      layer = next
    end
    @test optimistic
    # known numbers of cubes at each distance
    @test sizes == [18, 243, 3240, 43239]
  end

  @testset "The heuristic is consistent" begin
    goal = apply(SOLVED, scramble(30; seed = 0))
    consistent = true
    for seed = 1:500, target in (SOLVED, goal)
      cube = apply(SOLVED, scramble(30; seed))
      estimate = heuristic(cube, target)
      consistent &=
        all(abs(estimate - heuristic(next, target)) <= 1 for next in neighbours(cube))
    end
    @test consistent
    @inferred heuristic(SOLVED, goal)
  end

  @testset "Best solutions" begin
    # best costs also found with larger databases
    bounded(args...; kwargs...) =
      memory_bounded_astar(args...; maxstates = 1_000, kwargs...)
    # fixed scrambles, because the random numbers change with the version of Julia
    scrambles = [
      8 => "D2 B' F L D' F' R L",
      9 => "R' D F' R2 B F' U' L2 U2",
      7 => "D2 B' F L D' F' R L R' L2",
      10 => "R' D F' R2 B F' U' L2 U2 D2",
    ]
    for (cost, turns) in scrambles,
      search in (astar, idastar, bounded, anytime_astar, bidirectional_astar)

      start = apply(SOLVED, turns)
      res = search(neighbours, start, SOLVED; heuristic)
      @test res.status == :success
      @test res.cost == cost
      @test length(split(describe(res.path))) == cost
      @test apply(start, describe(res.path)) == SOLVED
    end
  end
end
