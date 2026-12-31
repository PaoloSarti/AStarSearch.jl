# The example of the documentation. Its main part doesn't run when it's included.
module PlanningExample
include(joinpath(dirname(@__DIR__), "examples", "planning.jl"))
end

@testset "Planning" begin
  using .PlanningExample:
    Action,
    LMCut,
    PlanningProblem,
    applyaction,
    ballcounts,
    blocks,
    hasfacts,
    findaction,
    gripper,
    logistics,
    nextfacts,
    plan,
    random_packages,
    random_towers,
    findplan,
    truefacts

  # A plan is valid if each action can be used and the last state has all the facts of the goal
  function isvalidplan(problem, res)
    state = problem.start
    total = 0
    for name in plan(problem, res.path)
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
    @test plan(problem, findplan(problem).path) == ["pick up 3", "put 3 on 2"]

    @test_throws ArgumentError blocks([[1, 2]], [[1], [3]])
    # too many facts
    @test_throws ArgumentError blocks([collect(1:11)], [collect(1:11)])
    # an action that needs nothing
    @test_throws ArgumentError PlanningProblem([Action("a", [], ["x"], [])], ["y"], ["x"])
  end

  @testset "Cheapest action" begin
    actions = [
      Action("expensive", ["a"], ["b"], ["a"]; cost = 3),
      Action("cheap", ["a"], ["b"], ["a"]; cost = 2),
      Action("other", ["a"], ["c"], ["a"]),
    ]
    problem = PlanningProblem(actions, ["a"], ["b"])
    res = findplan(problem)
    @test res.cost == 2
    @test plan(problem, res.path) == ["cheap"]
  end

  @testset "Goals that can't be reached" begin
    problem = PlanningProblem([Action("a", ["x"], ["y"], ["x"])], ["x"], ["z"])
    @test LMCut(problem)(problem.start) == Inf
    @test findplan(problem).status == :nopath
    # the heuristic ignores that x is removed, so it can't know that there isn't a plan
    problem = PlanningProblem([Action("a", ["x"], ["y"], ["x"])], ["x"], ["x", "y"])
    @test LMCut(problem)(problem.start) == 1
    @test findplan(problem).status == :nopath
  end

  @testset "Best plans" begin
    rng = MersenneTwister(1)
    problems = PlanningProblem[]
    for seed = 1:20
      push!(problems, blocks(random_towers(5; seed), random_towers(5; seed = seed + 100)))
      push!(problems, logistics(2, random_packages(2, 3; seed)))
      push!(problems, gripper(1 + seed % 4))
    end
    # the heuristic also has to work when the costs are all different, or 0
    for problem in problems[1:30]
      actions = [
        PlanningExample.PackedAction(a.name, a.needs, a.adds, a.removes, rand(rng, 0:6))
        for a in problem.actions
      ]
      push!(problems, PlanningProblem(problem.facts, actions, problem.start, problem.goal))
    end
    optimistic = true
    for problem in problems
      # without a heuristic the plan is surely the best one
      best = findplan(problem; heuristic = defaultheuristic)
      res = findplan(problem)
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
    problem = logistics(3, random_packages(3, 5; seed = 1))
    best = findplan(problem).cost
    for search in (anytime_astar, memory_bounded_astar, parallel_astar)
      res = findplan(problem; search)
      @test res.status == :success
      @test res.cost == best
      @test isvalidplan(problem, res)
    end
    @test best <= findplan(problem; weight = 2).cost <= 2best
  end

  @testset "Balls that are all the same" begin
    for balls = 1:8
      problem = gripper(balls)
      res = findplan(problem; heuristic = defaultheuristic)
      merged = findplan(problem; heuristic = defaultheuristic, key = ballcounts(problem))
      # two balls for each trip, and going back between two of them
      @test res.cost == merged.cost == 2balls + 2cld(balls, 2) - 1
      @test merged.closedsetsize <= res.closedsetsize
      @test isvalidplan(problem, merged)
    end
    problem = gripper(20)
    res = findplan(problem; heuristic = defaultheuristic, key = ballcounts(problem))
    @test res.cost == 59
    @test res.closedsetsize < 200
  end
end
