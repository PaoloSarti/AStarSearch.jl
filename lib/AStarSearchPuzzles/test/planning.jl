@testset "Planning" begin
  using AStarSearchPuzzles.PlanningPuzzle:
    Action,
    LMCut,
    PackedAction,
    applyaction,
    ballcounts,
    blocks,
    findaction,
    gripper,
    hasfacts,
    logistics,
    nextfacts,
    random_packages,
    random_towers,
    truefacts

  # A plan is valid if each action can be used and the last state has all the facts of the goal
  function isvalidplan(problem, res)
    state = problem.start
    total = 0
    for name in moves(problem, res.path)
      actions = filter(a -> a.name == name && hasfacts(state, a.needs), problem.actions)
      length(actions) == 1 || return false
      state = applyaction(only(actions), state)
      total += only(actions).cost
    end
    return hasfacts(state, problem.goal) && total == res.cost
  end

  @testset "Problems" begin
    problem = blocks([[1, 2], [3]], [[1, 2, 3]])
    @test Set(truefacts(problem, problem.goal)) == Set(["1 on table", "2 on 1", "3 on 2"])
    @test Set(truefacts(problem, problem.start)) == Set([
      "1 on table",
      "2 on 1",
      "3 on table",
      "2 is clear",
      "3 is clear",
      "hand is empty",
    ])
    # only the blocks on top can be moved
    @test Set(
      findaction(problem, problem.start, next).name for
      next in nextfacts(problem, problem.start)
    ) == Set(["take 2 from 1", "pick up 3"])
    @test moves(problem, solve(problem).path) == ["pick up 3", "put 3 on 2"]

    @test_throws ArgumentError blocks([[1, 2]], [[1], [3]])
    # too many facts
    @test_throws ArgumentError blocks([collect(1:11)], [collect(1:11)])
    # an action that needs nothing
    @test_throws ArgumentError Planning([Action("a", [], ["x"], [])], ["y"], ["x"])
  end

  @testset "Without actions or goal" begin
    @test_throws ArgumentError Planning([Action("a", ["x"], ["y"], [])], ["x"], [])
    for actions in (Action[], [])
      @test solve(Planning(actions, ["x"], ["x"])).cost == 0
      @test solve(Planning(actions, ["x"], ["y"])).status == :nopath
    end
  end

  @testset "Cheapest action" begin
    actions = [
      Action("expensive", ["a"], ["b"], ["a"]; cost = 3),
      Action("cheap", ["a"], ["b"], ["a"]; cost = 2),
      Action("other", ["a"], ["c"], ["a"]),
    ]
    problem = Planning(actions, ["a"], ["b"])
    res = solve(problem)
    @test res.cost == 2
    @test moves(problem, res.path) == ["cheap"]
  end

  @testset "Goals that can't be reached" begin
    problem = Planning([Action("a", ["x"], ["y"], ["x"])], ["x"], ["z"])
    @test LMCut(problem)(problem.start) == Inf
    @test solve(problem).status == :nopath
    # the heuristic ignores that x is removed, so it can't know that there isn't a plan
    problem = Planning([Action("a", ["x"], ["y"], ["x"])], ["x"], ["x", "y"])
    @test LMCut(problem)(problem.start) == 1
    @test solve(problem).status == :nopath
  end

  @testset "Best plans" begin
    rng = MersenneTwister(1)
    problems = Planning[]
    for i = 1:20
      push!(problems, blocks(random_towers(5; rng), random_towers(5; rng)))
      push!(problems, logistics(2, random_packages(2, 3; rng)))
      push!(problems, gripper(1 + i % 4))
    end
    # the heuristic also has to work when the costs are all different, or 0
    for problem in problems[1:30]
      actions = [
        PackedAction(a.name, a.needs, a.adds, a.removes, rand(rng, 0:6)) for
        a in problem.actions
      ]
      push!(problems, Planning(problem.facts, actions, problem.start, problem.goal))
    end
    optimistic = true
    for problem in problems
      # without a heuristic the plan is surely the best one
      best = solve(problem; heuristic = defaultheuristic)
      res = solve(problem)
      @test res.status == :success
      @test res.cost == best.cost
      @test res.closedsetsize <= best.closedsetsize
      @test isvalidplan(problem, res)
      heuristic = LMCut(problem)
      left = best.cost
      for (from, to) in zip(best.path, best.path[2:end])
        optimistic &= heuristic(from) <= left
        left -= findaction(problem, from, to).cost
      end
      optimistic &= heuristic(last(best.path)) == 0
    end
    @test optimistic
  end

  @testset "Other searches" begin
    problem = logistics(3, random_packages(3, 5; rng = MersenneTwister(1)))
    best = solve(problem).cost
    for search in (anytime_astar, memory_bounded_astar, parallel_astar)
      res = solve(problem, search)
      @test res.status == :success
      @test res.cost == best
      @test isvalidplan(problem, res)
    end
    @test best <= solve(problem; weight = 2).cost <= 2best
  end

  @testset "Balls that are all the same" begin
    for balls = 1:8
      problem = gripper(balls)
      res = solve(problem; heuristic = defaultheuristic)
      merged = solve(problem; heuristic = defaultheuristic, key = ballcounts(problem))
      # two balls for each trip, and going back between two of them
      @test res.cost == merged.cost == 2balls + 2cld(balls, 2) - 1
      @test merged.closedsetsize <= res.closedsetsize
      @test isvalidplan(problem, merged)
    end
    problem = gripper(20)
    res = solve(problem; heuristic = defaultheuristic, key = ballcounts(problem))
    @test res.cost == 59
    @test res.closedsetsize < 200
  end

  @testset "Display" begin
    problem = blocks([[1, 2]], [[2, 1]])
    @test repr("text/plain", problem) ==
          "Planning:\n1 on table\n2 on 1\n2 is clear\nhand is empty"
    @test shown(problem, problem.goal) == "2 on table\n1 on 2"
  end
end
