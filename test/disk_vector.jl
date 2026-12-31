using AStarSearch: BLOCKBYTES, CompactIndex, DiskVector, _close!, _delete!, _lookup, _store!

@testset "states on the disk" begin
  folder = mktempdir()

  @testset "same content as a vector" begin
    vector = DiskVector{Int}(folder)
    @test isempty(vector)
    count = 2 * BLOCKBYTES ÷ sizeof(Int) + 1
    for n = 1:count
      push!(vector, n)
    end
    @test length(vector.blocks) == 3
    vector[2] = -2
    vector[count] = -1
    @test vector == [1; -2; 3:(count - 1); -1]
    @test_throws BoundsError vector[0]
    @test_throws BoundsError vector[count + 1]
    @test_throws BoundsError vector[count + 1] = 1
    _close!(vector)
    @test isempty(vector)
    @test isempty(readdir(folder))
  end

  @testset "the index of the states grows" begin
    nodes = DiskVector{@NamedTuple{data::Int}}(folder)
    index = CompactIndex()
    initialslots = length(index.slots)
    # enough for two blocks
    count = 3 * 2^19
    for n = 1:count
      push!(nodes, (; data = n))
      _, place = _lookup(index, nodes, n)
      _store!(index, nodes, n, place, length(nodes))
      if n % 3 == 0
        # another node replaces the first one
        push!(nodes, (; data = n))
        _, place = _lookup(index, nodes, n)
        _store!(index, nodes, n, place, length(nodes))
      elseif n % 3 == 1
        _delete!(index, nodes, n)
      end
    end
    push!(nodes, (; data = 0))
    @test length(nodes.blocks) == 2
    @test length(index.slots) > initialslots
    @test index.used == count - length(1:3:count)
    # each group of 3 numbers has 4 nodes
    expected(n) = n % 3 == 1 ? 0 : 4 * ((n - 1) ÷ 3) + (n % 3 == 2 ? 2 : 4)
    @test all(n -> first(_lookup(index, nodes, n)) == expected(n), 1:count)
    _close!(nodes)
  end

  @testset "not enough space" begin
    # also used directly by the systems that can't reserve the space in another way
    mktemp(folder) do _, file
      write(file, "abc")
      AStarSearch._writezeros!(file, 1000)
      @test filesize(file) == 1003
    end
    if Sys.islinux()
      # writing to this device always fails because of a full disk
      open("/dev/full", "r+") do file
        @test_throws SystemError AStarSearch._reserve!(file, 1000)
      end
    end
  end

  @testset "$search" for search in (astar, parallel_astar)
    @testset "same results as in memory" begin
      rng = MersenneTwister(3)
      for i = 1:50
        n = 12
        weights = [rand(rng) < 0.3 ? rand(rng, 1:9) : 0 for _ = 1:n, _ = 1:n]
        neighbours(s) = findall(>(0), weights[s, :])
        # the second kind of cost isn't an integer like the first estimate
        cost(a, b) = isodd(i) ? weights[a, b] : weights[a, b] / 2
        key = i % 4 < 2 ? identity : string
        reopen_closedset = i % 3 == 0
        expected, res = map((nothing, folder)) do folder
          return search(neighbours, 1, n; cost, key, reopen_closedset, folder)
        end
        @test typeof(res) == typeof(expected)
        @test res.status == expected.status
        @test res.path[1] == 1
        # otherwise the path returned by `parallel_astar` can change each time
        if res.status == :success
          @test res.cost == expected.cost
          @test sum(k -> cost(res.path[k - 1], res.path[k]), 2:length(res.path)) == res.cost
        end
      end
    end

    @testset "more than one block" begin
      # 640,000 states: a block has 262,144 of them, also with 2 tasks that have half each
      size = 800
      grid((x, y)) = ((min(x + 1, size), y), (x, min(y + 1, size)))
      options = search == parallel_astar ? (; ntasks = 2) : (;)
      res = @inferred search(grid, (1, 1), (size, size); folder, options...)
      @test res.status == :success
      @test res.cost == 2 * (size - 1)
      @test length(res.path) == res.cost + 1
      @test res.closedsetsize + res.opensetsize == size^2 - 1
    end

    @testset "other ways to end" begin
      grid((x, y)) = [(x + 1, y), (x, y + 1)]
      # many states are deleted
      res = search(grid, (0, 0), (9, 9); maxcost = 18, enable_closedset = false, folder)
      @test res.status == :success
      @test search(grid, (0, 0), (9, 9); maxcost = 17, folder).status == :nopath
      @test search(grid, (0, 0), (-1, 0); timeout = 0.1, folder).status == :timeout
    end

    @testset "errors" begin
      # states or costs that can't be stored
      @test_throws "isbitstype" search(s -> [s * "a"], "", "aa"; folder)
      @test_throws "isbitstype" search(
        s -> [s + 1],
        0,
        5;
        heuristic = (_, _) -> big(0),
        folder,
      )
      @test_throws "doesn't exist" search(
        s -> [s + 1],
        0,
        5;
        folder = joinpath(folder, "no"),
      )
      failing(s) = s == 1000 ? error("failed") : [s + 1, s + 2]
      @test_throws "failed" search(failing, 0, 10_000; folder)
    end

    @test isempty(readdir(folder))
  end
end
