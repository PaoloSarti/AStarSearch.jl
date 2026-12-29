@testset "Pattern database" begin
  @testset "permutationindex" begin
    for (k, n) in ((1, 5), (3, 5), (5, 5), (2, 70), (2, 200))
      # in the order of the index, that is the lexicographic one
      arrangements = [()]
      for _ = 1:k
        arrangements = [(a..., p) for a in arrangements for p = 0:(n - 1) if !(p in a)]
      end
      @test permutationcount(k, n) == length(arrangements)
      @test [permutationindex(a, n) for a in arrangements] == eachindex(arrangements)
    end
    @test permutationcount(0, 5) == 1
    @test permutationindex([63, 0], 64) == 63 * 63 + 1
    @test permutationindex(Int8.((2, 1)), 3) == 6
    @inferred permutationindex((2, 1), 3)
  end

  # cells of a 5x5 grid
  moves((x, y)) = [
    (a, b) for (a, b) in ((x + 1, y), (x - 1, y), (x, y + 1), (x, y - 1)) if
    1 <= a <= 5 && 1 <= b <= 5
  ]
  index((x, y)) = x + 5(y - 1)

  @testset "Moves that cost 1" begin
    database = PatternDatabase(moves, (1, 1); index, size = 25)
    @test database((1, 1)) === 0
    @test all(database((x, y)) == x + y - 2 for x = 1:5, y = 1:5)
    @test sizeof(database.costs) == 25
    @inferred database((3, 4))
  end

  @testset "Same costs as astar on random graphs" begin
    rng = MersenneTwister(1)
    # costs with zeros, integers in a wider type, and fractions
    for (type, possiblecosts) in
        ((UInt8, 0:3), (UInt16, 0:1000), (Float64, 0:0.1:2), (Float32, 0:0.25:2))
      n = 40
      weights = Dict(
        (i, j) => rand(rng, possiblecosts) for i = 1:(n - 1) for j in rand(rng, 1:n, 2)
      )
      neighbours(i) = [j for j = 1:n if haskey(weights, (i, j))]
      predecessors(j) = [i for i = 1:n if haskey(weights, (i, j))]
      cost(i, j) = weights[(i, j)]
      database =
        PatternDatabase(neighbours, 1; index = identity, size = n, predecessors, cost, type)
      for i = 1:n
        res = astar(neighbours, i, 1; cost, heuristic = (_, _) -> zero(type))
        if res.status == :success
          @test database(i) ≈ res.cost
        else
          @test database(i) == typemax(type)
        end
      end
      @test database(n) == typemax(type)
    end
  end

  @testset "Costs that don't fit in the table" begin
    line(i) = filter(in(1:300), [i - 1, i + 1])
    @test_throws ArgumentError PatternDatabase(line, 1; index = identity, size = 300)
    database = PatternDatabase(line, 1; index = identity, size = 300, type = UInt16)
    @test database(300) == 299
    # 254 is the highest cost, 255 is for the patterns that can't reach the goal
    short(i) = filter(in(1:255), [i - 1, i + 1])
    database = PatternDatabase(short, 1; index = identity, size = 256)
    @test database(255) == 254
    @test database(256) == 255
    @test_throws InexactError PatternDatabase(
      line,
      1;
      index = identity,
      size = 300,
      cost = (_, _) -> 0.5,
    )
  end
end
