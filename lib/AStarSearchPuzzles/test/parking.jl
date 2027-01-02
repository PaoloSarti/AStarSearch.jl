@testset "Parking" begin
  using AStarSearchPuzzles.ParkingPuzzle: Box, Lot, Pose, garage, street
  # other puzzles use some of the same names
  P = AStarSearchPuzzles.ParkingPuzzle
  near(a, b) = hypot(a.x - b.x, a.y - b.y) < 1e-9 && P.turn(a, b) < 1e-9

  @testset "Drive" begin
    origin = Pose(0, 0, 0)
    @test near(P.drive(Pose(1, 2, 90), 0.0, 3.0), Pose(1, 5, 90))
    @test near(P.drive(Pose(1, 2, 90), 0.0, -3.0), Pose(1, -1, 90))
    # a quarter of the tightest circle
    quarter = P.RADIUS * pi / 2
    @test near(P.drive(origin, 1.0, quarter), Pose(5, 5, 90))
    @test near(P.drive(origin, -1.0, quarter), Pose(5, -5, -90))
    @test near(P.drive(origin, 1.0, -quarter), Pose(-5, 5, -90))
    # with half of the steering the circle is twice as large
    @test near(P.drive(origin, 0.5, 2quarter), Pose(10, 10, 90))
    @test [P.drive(origin, 1.0, distance).gear for distance in (1.0, -1.0)] == [1, -1]
    # each move can be undone
    pose = Pose(3, 4, 200)
    @test all(s -> near(P.drive(P.drive(pose, s, 0.6), s, -0.6), pose), P.STEERING)
  end

  @testset "Obstacles" begin
    car = Box(5, 5)
    @test all(
      isapprox.(collect.(P.corners(car)), [[7.1, 5.9], [2.9, 5.9], [2.9, 4.1], [7.1, 4.1]]),
    )
    @test P.touch(car, Box(5, 6.7))
    @test !P.touch(car, Box(5, 6.9))
    @test P.touch(car, Box(9.1, 5))
    @test !P.touch(car, Box(9.3, 5))
    # a diagonal one near a corner: only its own sides are between them
    @test !P.touch(car, Box(8.5, 7.3, 4, 2; degrees = -45))
    @test P.touch(car, Box(7.5, 6.3, 4, 2; degrees = -45))
    # the same result as looking for a point in both of them
    rng = Xoshiro(1)
    points = [(x, y) for x = -1:0.02:1, y = -1:0.02:1]
    for _ = 1:200
      a, b = (Box(3rand(rng), 3rand(rng), 2, 1; degrees = 360rand(rng)) for _ = 1:2)
      u, v = P.side(a)
      common = any(points) do (f, s)
        x, y = a.x + f * a.frontx + s * u, a.y + f * a.fronty + s * v
        return all(value -> abs(value) <= 1, P.within(b, x, y))
      end
      # the points are 2 cm apart, so they can miss a smaller overlap
      common && @test P.touch(a, b)
      smaller = Box(b.x, b.y, 1.9, 0.9; degrees = atand(b.fronty, b.frontx))
      common || @test !P.touch(a, smaller)
    end

    lot = Lot(10, 4, [Box(8, 2, 1, 1)])
    @test P.isfree(lot, Pose(1, 2, 0))
    @test !P.isfree(lot, Pose(0.8, 2, 0))  # closer than 10 cm to the border
    @test !P.isfree(lot, Pose(4.1, 2, 0))  # and to the box
    # it would go through the box, even if it ends in a free position
    small = Lot(20, 4, [Box(8, 2, 0.1, 0.1)])
    @test P.isfree(small, Pose(1, 2, 0)) && P.isfree(small, Pose(10, 2, 0))
    @test !P.canmove(small, Pose(1, 2, 0), 0.0, 9.0)
    @test P.canmove(small, Pose(1, 2, 0), 0.0, 2.0)
  end

  @testset "Costs and heuristic" begin
    forward, backward = P.Pose(0, 0, 0, 1), P.Pose(0, 0, 0, -1)
    @test P.movecost(Pose(0, 0, 0), forward) == P.movecost(forward, forward) == 0.6
    @test P.movecost(Pose(0, 0, 0), backward) == P.movecost(backward, backward) == 1.2
    @test P.movecost(forward, backward) == 3.2
    @test P.movecost(backward, forward) == 2.6
    @test P.turn(Pose(0, 0, 350), Pose(0, 0, 20)) ≈ deg2rad(30)
    @test P.parkingheuristic(Pose(3, 4, 0), Pose(0, 0, 0)) ≈ 4.75
    @test P.parkingheuristic(Pose(0, 1, 185), Pose(0, 0, 0)) ≈ 5 * deg2rad(170)
    # it is consistent, and 0 in all the positions where the car is parked
    empty = Lot(100, 100, [])
    goal = Pose(50, 50, 30)
    rng = Xoshiro(2)
    for _ = 1:1000
      pose = Pose(40 + 20rand(rng), 40 + 20rand(rng), 360rand(rng))
      estimate = P.parkingheuristic(pose, goal)
      @test all(P.carmoves(empty, pose)) do next
        return estimate <= P.movecost(pose, next) + P.parkingheuristic(next, goal) + 1e-9
      end
      @test P.isparked(pose, goal) == (estimate == 0)
    end
    @test P.isparked(Pose(50.1, 50.1, 33), goal)
  end

  @testset "Bins" begin
    pose = Pose(1.1, 2.1, 0)
    @test P.bin(pose, 0.25) == P.bin(Pose(1.2, 2.2, 359), 0.25) == (4, 8, 0, 0)
    @test P.bin(Pose(1.1, 2.1, 90), 0.25) == (4, 8, 18, 0)
    @test P.bin(Pose(1.1, 2.1, 90), 0.5) == (2, 4, 9, 0)
    @test P.bin(P.Pose(1.1, 2.1, 0, -1), 0.25) == (4, 8, 0, -1)
  end

  # Without the margin, and much more often than the search does
  function isvalid(puzzle, path)
    return all(zip(path, path[2:end])) do (a, b)
      distance = P.STEP * b.gear
      steering = argmin(
        s -> (next = P.drive(a, s, distance); hypot(next.x - b.x, next.y - b.y)),
        P.STEERING,
      )
      return near(P.drive(a, steering, distance), b) && all(0.01:0.01:1) do t
        car = P.carbox(P.drive(a, steering, t * distance))
        return P.inside(puzzle.lot, car) && !any(box -> P.touch(car, box), puzzle.lot.boxes)
      end
    end
  end

  @testset "Parked" begin
    for puzzle in (Parking(), garage()), search in (astar, anytime_astar, breadthfirst)
      res = solve(puzzle, search)
      @test res.status == :success
      @test first(res.path) == puzzle.start
      @test P.isparked(last(res.path), puzzle.goal)
      @test isvalid(puzzle, res.path)
      search == breadthfirst && continue
      @test res.cost ≈ sum(P.movecost.(res.path[1:(end - 1)], res.path[2:end]))
      # there isn't enough space to enter forwards
      @test any(startswith("backward"), moves(puzzle, res.path))
    end
    # with the default bins it doesn't always find a path, because the order of the states changes
    wide = street(8; bin = 0.125)
    res = solve(wide, parallel_astar)
    @test res.status == :success
    @test isvalid(wide, res.path)
    puzzle = garage()
    @test solve(puzzle; weight = 2).closedsetsize < solve(puzzle).closedsetsize
    # smaller bins find a better path, with more states
    coarse, fine = solve(street(; bin = 0.5)), solve(street(; bin = 0.125))
    @test fine.cost < coarse.cost
    @test fine.closedsetsize > coarse.closedsetsize
    # the space is too short
    @test solve(street(5)).status == :nopath
    @test_throws ArgumentError solve(puzzle, bidirectional_astar)
  end

  @testset "Puzzle" begin
    lot = Lot(8, 4, [Box(7, 2.6, 1, 0.8)])
    start, goal = Pose(1.2, 1.5, 0), Pose(1.8, 1.5, 0)
    puzzle = Parking(lot, start, goal)
    res = solve(puzzle; isgoal = (pose, goal) -> near(pose, goal))
    @test moves(puzzle, res.path) == ["forward"]
    @test repr("text/plain", puzzle) ==
          "Parking:\n................\n.............##.\n.@@@@@@@>X......\n................"
    # upwards, and next to the goal
    @test shown(puzzle, Pose(5, 0.9, 90)) ==
          "........^^^^....\n........@@@@.##.\n..XXXXXX@@@@....\n........@@@@...."
    for gear in (1, -1)
      path = [start; [P.drive(start, steering, 0.6gear) for steering in P.STEERING]]
      names = [only(moves(puzzle, [start, next])) for next in path[2:end]]
      steering = [", right", ", half right", "", ", half left", ", left"]
      @test names == (gear == 1 ? "forward" : "backward") .* steering
    end
    @test_throws ArgumentError Parking(lot, Pose(0, 1.5, 0), goal)
    @test_throws ArgumentError Parking(lot, start, Pose(6, 3, 0))
    @test_throws ArgumentError Parking(lot, start, goal; bin = 0)
  end
end
