using AStarSearch: CompactIndex, MAXLOAD, _delete!, _indextype, _lookup, _store!

# All the states have one of 4 hashes
struct Colliding
  value::Int
end
Base.hash(s::Colliding, h::UInt) = hash(s.value % 4, h)

# Converting it changes it
struct Lossy
  value::Int
end
Base.convert(::Type{Int}, s::Lossy) = s.value

@testset "state index" begin
  @testset "the states are only stored in the nodes, unless there is a custom key" begin
    @test _indextype(identity, Int) == CompactIndex
    @test _indextype(string, String) == Dict{String, Int64}
    # there is nothing to save with references to the states
    @test _indextype(identity, String) == Dict{String, Int64}
  end

  # the same random changes to the index and to a dictionary
  @testset "same content as a dictionary, $State" for (State, count) in
                                                      ((Int, 20_000), (Colliding, 300))
    rng = MersenneTwister(1)
    nodes = NamedTuple{(:data,), Tuple{State}}[]
    index = CompactIndex()
    expected = Dict{State, Int64}()
    for _ = 1:(5 * count)
      state = State(rand(rng, 1:count))
      nodeindex, place = _lookup(index, nodes, state)
      nodeindex == get(expected, state, 0) || error("wrong node of $state")
      if rand(rng) < 0.3
        # nothing changes if the state isn't there
        _delete!(index, nodes, state)
        delete!(expected, state)
      else
        push!(nodes, (data = state,))
        _store!(index, nodes, state, place, length(nodes))
        expected[state] = length(nodes)
      end
    end
    @test index.used == length(expected)
    @test all(1:count) do value
      state = State(value)
      return first(_lookup(index, nodes, state)) == get(expected, state, 0)
    end
    # with fewer empty slots it would be slow to look up a new state
    @test ispow2(length(index.slots))
    @test index.used <= MAXLOAD * length(index.slots)
  end

  @testset "$search, same results as with a dictionary" for search in
                                                            (astar, parallel_astar)
    # `key = s -> s` gives the same keys as the default, but the search can't know it
    rng = MersenneTwister(2)
    same = map(1:200) do i
      n = 12
      weights = [rand(rng) < 0.3 ? rand(rng, 1:9) : 0 for _ = 1:n, _ = 1:n]
      State = isodd(i) ? Int : Colliding
      value(s) = s isa Int ? s : s.value
      neighbours(s) = State.(findall(>(0), weights[value(s), :]))
      cost(a, b) = weights[value(a), value(b)]
      results = map((identity, s -> s)) do key
        return search(neighbours, State(1), State(n); cost, key)
      end
      # if there isn't a path to the goal, the one returned by `parallel_astar` can change each time
      return allequal([
        (res.status, res.status == :success ? res.cost : 0) for res in results
      ])
    end
    @test all(same)
  end

  @testset "$search, without the closed set" for search in (astar, parallel_astar)
    # many states are deleted: only paths that don't have loops
    next((x, y)) = [(x + 1, y), (x, y + 1)]
    for key in (identity, string)
      res = search(next, (0, 0), (9, 9); maxcost = 18, enable_closedset = false, key)
      @test res.status == :success
      @test res.cost == 18
    end
  end

  @testset "$search, neighbours of another type" for search in (astar, parallel_astar)
    # equal to the states that they are converted to
    res = search(n -> Int32[n + 1, n - 1], 0, 5)
    @test res.path == 0:5
    @test search(v -> [1:(length(v) + 1)], [1], [1, 2, 3]).cost == 2
  end

  @testset "neighbours that change when they are converted" begin
    @test_throws ArgumentError astar(n -> [Lossy(1)], 0, 5)
  end
end
