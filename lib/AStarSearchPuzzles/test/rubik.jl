@testset "Rubik's Cube" begin
  using AStarSearchPuzzles.RubikPuzzle: EDGETURNS, stickers, turntable
  using AStarSearchPuzzles.RubikPuzzle:
    CORNERS, CORNERTURNS, CubeHeuristic, EDGES, SOLVED, TURNNAMES
  using AStarSearchPuzzles.RubikPuzzle: apply, nextcubes, place, relative, scramble, turn
  randomcube(seed) = apply(SOLVED, scramble(30; rng = MersenneTwister(seed)))

  # smaller groups than the default ones, to make the databases in a short time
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
    # the tables are filled when the package is compiled
    @test (stickers(:corner), stickers(:edge)) == (CORNERS, EDGES)
    @test (turntable(CORNERS), turntable(EDGES)) == (CORNERTURNS, EDGETURNS)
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
    a = randomcube(1)
    b = randomcube(2)
    @test relative(a, SOLVED) == a
    @test relative(a, a) == SOLVED
    # the same turns go from the relative cube to the solved one
    @test all(
      relative(turn(a, t), b) == turn(relative(a, b), t) for t in eachindex(TURNNAMES)
    )
    @test all(heuristic(next, a) <= 1 for next in nextcubes(a))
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
      for cube in layer, neighbour in nextcubes(cube)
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
    goal = randomcube(0)
    consistent = true
    for seed = 1:500, target in (SOLVED, goal)
      cube = randomcube(seed)
      estimate = heuristic(cube, target)
      consistent &=
        all(abs(estimate - heuristic(next, target)) <= 1 for next in nextcubes(cube))
    end
    @test consistent
    @inferred heuristic(SOLVED, goal)
  end

  @testset "Best solutions" begin
    # best costs also found with larger databases
    # fixed scrambles, because the random numbers change with the version of Julia
    scrambles = [
      8 => "D2 B' F L D' F' R L",
      9 => "R' D F' R2 B F' U' L2 U2",
      7 => "D2 B' F L D' F' R L R' L2",
      10 => "R' D F' R2 B F' U' L2 U2 D2",
    ]
    for (cost, turns) in scrambles,
      (search, kwargs) in (
        (astar, (;)),
        (idastar, (;)),
        (memory_bounded_astar, (; maxstates = 1_000)),
        (anytime_astar, (;)),
        (bidirectional_astar, (;)),
      )

      puzzle = RubiksCube(turns)
      res = solve(puzzle, search; heuristic, kwargs...)
      @test res.status == :success
      @test res.cost == cost
      solution = moves(puzzle, res.path)
      @test length(solution) == cost
      @test apply(puzzle.cube, join(solution, " ")) == SOLVED
    end

    # the default databases take several minutes while the coverage is measured, so use these ones
    AStarSearchPuzzles.RubikPuzzle.DEFAULTHEURISTIC.value[] = heuristic
    cost, turns = scrambles[1]
    @test solve(RubiksCube(turns)).cost == cost
  end

  @testset "Puzzle" begin
    @test RubiksCube("").cube == SOLVED
    @test RubiksCube(1).cube in nextcubes(SOLVED)
    @test RubiksCube(9; rng = MersenneTwister(1)) == RubiksCube(9; rng = MersenneTwister(1))
    @test_throws ArgumentError RubiksCube("R X")
    names = split(scramble(100))
    @test length(names) == 100
    @test all(first(a) != first(b) for (a, b) in zip(names, names[2:end]))
  end

  @testset "Display" begin
    @test repr("text/plain", RubiksCube("")) == """
    RubiksCube:
          U U U
          U U U
          U U U
    L L L F F F R R R B B B
    L L L F F F R R R B B B
    L L L F F F R R R B B B
          D D D
          D D D
          D D D"""
    # what is in front goes to the top, then to the back and to the bottom
    @test repr("text/plain", RubiksCube("R")) == """
    RubiksCube:
          U U F
          U U F
          U U F
    L L L F F D R R R U B B
    L L L F F D R R R U B B
    L L L F F D R R R U B B
          D D B
          D D B
          D D B"""
    # only the edges are flipped
    @test repr(
      "text/plain",
      RubiksCube("U R2 F B R B2 R U2 L B2 R U' D' R2 F R' L B2 U2 F2"),
    ) == """
    RubiksCube:
          U B U
          L U R
          U F U
    L U L F U F R U R B U B
    B L F L F R F R B R B L
    L D L F D F R D R B D B
          D F D
          L D R
          D B D"""
    # a checkerboard
    @test repr("text/plain", RubiksCube("R2 L2 U2 D2 F2 B2")) == """
    RubiksCube:
          U D U
          D U D
          U D U
    L R L F B F R L R B F B
    R L R B F B L R L F B F
    L R L F B F R L R B F B
          D U D
          U D U
          D U D"""
    # each turn moves 12 stickers to other faces, and there are always 9 for each color
    solved = shown(RubiksCube(""), SOLVED)
    for cube in nextcubes(SOLVED)
      text = shown(RubiksCube(""), cube)
      @test count(collect(text) .!= collect(solved)) == 12
      @test all(count(face, text) == 9 for face in "URFDLB")
    end
  end
end
