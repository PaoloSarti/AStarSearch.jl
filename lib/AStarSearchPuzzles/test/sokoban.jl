@testset "Sokoban" begin
  using AStarSearchPuzzles: neighbours
  using AStarSearchPuzzles.SokobanPuzzle:
    LEVELS, Warehouse, contains, each, isfrozen, single
  using AStarSearchPuzzles.SokobanPuzzle:
    UNREACHABLE, deadsquares, matching, matchingandfrozen

  directions = Dict(zip("ulrd", CartesianIndex.([(-1, 0), (0, -1), (0, 1), (1, 0)])))

  # A level as walls, goals, boxes and player, without using the code of the example
  function parselevel(text)
    places = Dict(
      CartesianIndex(i, j) => c for (i, line) in enumerate(split(text, '\n')) for
      (j, c) in enumerate(line)
    )
    find(symbols) = Set(place for (place, c) in places if c in symbols)
    return find('#'), find(".+*"), find("\$*"), only(find("@+"))
  end

  # A step of the player, or nothing if it's not possible
  function step(walls, boxes, player, direction)
    to = player + direction
    to in walls && return nothing
    to in boxes || return boxes, to
    (to + direction in walls || to + direction in boxes) && return nothing
    return push!(delete!(copy(boxes), to), to + direction), to
  end

  # Play a solution. Returns if it solves the level and the number of pushes
  function play(text, solution)
    walls, goals, boxes, player = parselevel(text)
    count = 0
    for letter in solution
      moved = step(walls, boxes, player, directions[lowercase(letter)])
      moved === nothing && return false, count
      @test isuppercase(letter) == (moved[1] != boxes)
      count += isuppercase(letter)
      boxes, player = moved
    end
    return boxes == goals, count
  end

  # The fewest pushes, trying all the steps of the player
  function fewestpushes(text)
    walls, goals, boxes, player = parselevel(text)
    seen = Set([(boxes, player)])
    current, pushed = [(boxes, player)], 0
    while !isempty(current)
      next = empty(current)
      for state in current # it grows during the loop
        state[1] == goals && return pushed
        for direction in values(directions)
          moved = step(walls, state..., direction)
          (moved === nothing || moved in seen) && continue
          # the states after a push wait for all the ones before it
          if moved[1] == state[1]
            push!(seen, moved)
            push!(current, moved)
          else
            push!(next, moved)
          end
        end
      end
      current = unique(filter(!in(seen), next))
      union!(seen, current)
      pushed += 1
    end
    return Inf
  end

  # A closed room with everything in random places, so many of them are impossible. The boxes don't
  # start next to the outer walls, where they are often stuck
  function randomlevel(rng, height, width, boxes, walls)
    while true
      room = fill('#', height + 2, width + 2)
      room[2:(end - 1), 2:(end - 1)] .= ' '
      room[rand(rng, vec(CartesianIndices((2:(height + 1), 2:(width + 1)))), walls)] .= '#'
      free = shuffle(rng, findall(==(' '), room))
      isinside(place) = 2 < place[1] < height + 1 && 2 < place[2] < width + 1
      sort!(free; by = !isinside)
      isinside(free[boxes]) && length(free) > 2boxes || continue
      room[free[1:boxes]] .= '$'
      others = shuffle(rng, free[(boxes + 1):end])
      room[others[1:boxes]] .= '.'
      room[others[end]] = '@'
      text = join((String(line) for line in eachrow(room)), '\n')
      try
        Sokoban(text)
        return text
      catch err
        # a part of the room is closed
        err isa ArgumentError || rethrow()
      end
    end
  end

  # All the states after the start, and the exact cost from each one to the goal
  function exactcosts(level)
    states = [level.start]
    index = Dict(level.start => 1)
    previous = [Int[]]
    i = 0
    while i < length(states)
      i += 1
      for next in neighbours(level, states[i])
        j = get!(index, next) do
          push!(states, next)
          push!(previous, Int[])
          return length(states)
        end
        push!(previous[j], i)
      end
    end
    costs = fill(Inf, length(states))
    queue = findall(state -> state.boxes == level.goals, states)
    costs[queue] .= 0
    for j in queue, i in previous[j] # it grows during the loop
      if costs[i] == Inf
        costs[i] = costs[j] + 1
        push!(queue, i)
      end
    end
    return Dict(zip(states, costs))
  end

  @testset "Moves" begin
    level = Sokoban("#######\n#@ \$ .#\n#######")
    @test length(level.around) == 5
    @test (level.start.boxes, level.goals) == (single(3), single(5))
    @test level.start.player == level.player == 1
    # the player can't go to the other side, so there is only one push
    next = only(neighbours(level, level.start))
    @test next == Warehouse(single(4), 1)
    # in one column a box can only be pulled until there is space for the player
    @test level.pushes == [UNREACHABLE 3 2 1 0]
    @test each(level.dead) == [1]
    res = solve(level)
    @test (res.status, res.cost) == (:success, 2)
    @test join(moves(level, res.path)) == "rRR"

    # the same reachable squares are the same state
    @test Sokoban("####\n#@ #\n#\$ #\n#. #\n####").start ==
          Sokoban("####\n# @#\n#\$ #\n#. #\n####").start

    # the text can come from a file made on Windows
    @test Sokoban("####\r\n#@ #\r\n#\$ #\r\n#. #\r\n####\r\n").start ==
          Sokoban("####\n#@ #\n#\$ #\n#. #\n####").start

    # already solved
    level = Sokoban("####\n#@*#\n####")
    @test solve(level).cost == 0
    @test join(moves(level, solve(level).path)) == ""
  end

  @testset "Display" begin
    for text in LEVELS
      @test repr("text/plain", Sokoban(text)) == "Sokoban:\n" * chomp(text)
    end
    text = "#####\n#+\$*#\n#####"
    @test repr("text/plain", Sokoban(text)) == "Sokoban:\n" * text
    # after a push
    level = Sokoban("#######\n#@ \$ .#\n#######")
    @test shown(level, only(neighbours(level, level.start))) == "#######\n#@  \$.#\n#######"
  end

  @testset "Wrong levels" begin
    @test_throws ArgumentError Sokoban("####\n#\$.#\n####")
    @test_throws ArgumentError Sokoban("#######\n#@@\$. #\n#######")
    @test_throws ArgumentError Sokoban("#######\n#@\$   #\n#######")
    @test_throws ArgumentError Sokoban("########\n#@ \$ #.#\n########")
    @test_throws ArgumentError Sokoban("@" * " "^128)
    # the largest one
    level = Sokoban("@\$" * " "^125 * ".")
    @test contains(level.goals, 128)
    @test solve(level).cost == 126
  end

  @testset "Dead ends" begin
    # a box in a corner
    level = Sokoban("######\n#\$ @ #\n#   .#\n######")
    @test deadsquares(level, level.start) == Inf
    @test matching(level, level.start) == Inf
    # two boxes along the same wall, with only one goal there
    level = Sokoban("#######\n# \$ \$ #\n#  @  #\n# .   #\n#  .  #\n#     #\n#######")
    @test deadsquares(level, level.start) == Inf
    level = Sokoban("#######\n#.\$ \$ #\n#  @  #\n#  .  #\n#     #\n#######")
    @test deadsquares(level, level.start) == 0
    @test matching(level, level.start) == Inf
    # four boxes in a square, that can't be pushed but could reach the goals one by one
    level = Sokoban(
      "########\n#      #\n# .. @ #\n# ..   #\n#  \$\$  #\n#  \$\$  #\n#      #\n########",
    )
    @test matching(level, level.start) < Inf
    @test matchingandfrozen(level, level.start) == Inf
    # on the goals they are fine
    solved = Warehouse(level.goals, 1)
    @test all(box -> isfrozen(level, solved.boxes, box), each(solved.boxes))
    @test matchingandfrozen(level, solved) == 0
    @test solve(level).status == :nopath
  end

  @testset "The heuristics are optimistic and consistent" begin
    rng = MersenneTwister(1)
    impossible = ignored = 0
    for boxes = 1:3, _ = 1:40
      level = Sokoban(randomlevel(rng, 4, 5, boxes, 3))
      exact = exactcosts(level)
      impossible += count(==(Inf), values(exact))
      for heuristic in (deadsquares, matching, matchingandfrozen)
        costs = Dict(state => heuristic(level, state) for state in keys(exact))
        # the states that are ignored are really impossible
        @test all(costs[state] <= exact[state] for state in keys(exact))
        @test all(
          costs[state] == Inf || costs[state] <= 1 + costs[next] for state in keys(exact)
          for next in neighbours(level, state)
        )
        if heuristic == matchingandfrozen
          ignored += count(==(Inf), values(costs))
        end
      end
    end
    @test impossible ÷ 2 < ignored <= impossible
  end

  @testset "Best solutions" begin
    rng = MersenneTwister(2)
    solved = 0
    for boxes = 1:3, _ = 1:15
      text = randomlevel(rng, 4, 5, boxes, 3)
      level = Sokoban(text)
      best = fewestpushes(text)
      solved += best < Inf
      for (search, kwargs) in (
        (astar, (;)),
        (astar, (; heuristic = matching(level))),
        (astar, (; heuristic = deadsquares(level))),
        (parallel_astar, (;)),
        (idastar, (;)),
        (parallel_idastar, (;)),
        (memory_bounded_astar, (; maxstates = 50)),
        (anytime_astar, (;)),
        (breadthfirst, (;)),
      )
        res = solve(level, search; kwargs...)
        @test res.status == (best < Inf ? :success : :nopath)
        if res.status == :success
          @test res.cost == best
          @test play(text, join(moves(level, res.path))) == (true, best)
        end
      end
    end
    @test 15 < solved < 45
  end

  @testset "Levels of the example" begin
    for (text, best) in zip(LEVELS, (22, 33, 31))
      level = Sokoban(text)
      res = solve(level)
      @test res.cost == best
      @test play(text, join(moves(level, res.path))) == (true, best)
      @test res.closedsetsize < solve(level; heuristic = matching(level)).closedsetsize
      # with a weight the solution can be longer
      weighted = solve(level; weight = 2)
      @test best <= weighted.cost <= 2best
      @test play(text, join(moves(level, weighted.path))) == (true, weighted.cost)
    end
  end
end
