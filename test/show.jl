# a state that is printed on two lines
struct TwoLines
  n::Int
end
Base.show(io::IO, state::TwoLines) = print(io, state.n, " |\n  ", state.n)

@testset "Display of the results" begin
  shown(result; columns = 80) =
    repr(MIME("text/plain"), result; context = :displaysize => (24, columns))

  @testset "summary" begin
    result = astar(n -> [n + 1, 2n], 1, 100)
    @test result.path == [1, 2, 3, 6, 12, 24, 25, 50, 100]
    @test shown(result) == """
      AStarResult: success
        path: 9 states, from 1 to 100
        cost: 8
        closedsetsize: $(result.closedsetsize)
        opensetsize: $(result.opensetsize)"""

    result = anytime_astar(n -> [n + 1, 2n], 1, 100)
    @test shown(result) == """
      AnytimeAStarResult: success
        path: 9 states, from 1 to 100
        cost: 8
        closedsetsize: $(result.closedsetsize)
        opensetsize: $(result.opensetsize)
        bound: 1.0"""

    # the other ways to print it still have the whole path
    @test occursin("[1, 2, 3, 6, 12, 24, 25, 50, 100]", repr(result))
  end

  @testset "paths with less than two states" begin
    result = astar(n -> Int[], 1, 2)
    @test startswith(shown(result), "AStarResult: nopath\n  path: 1 state, 1\n  cost: 0\n")
    empty = AStarResult{Int, Int}(:nopath, Int[], 0, 0, 0)
    @test occursin("\n  path: 0 states\n", shown(empty))
  end

  @testset "big states are cut" begin
    for states in (
      [zeros(Int, 100, 100), ones(Int, 100, 100)],
      ["a"^1000, "b"^1000],
      ["漢"^1000, "字"^1000],
      ["a"^1000],
    )
      result = AStarResult{eltype(states), Int}(:success, states, 1, 1, 1)
      for columns in (60, 80, 200)
        lines = split(shown(result; columns), '\n')
        @test length(lines) == 5
        @test all(line -> textwidth(line) <= columns, lines)
        @test occursin('…', lines[2])
      end
    end
  end

  @testset "states printed on more lines" begin
    result = AStarResult{TwoLines, Int}(:success, [TwoLines(1), TwoLines(2)], 1, 1, 1)
    @test occursin("\n  path: 2 states, from 1 | 1 to 2 | 2\n", shown(result))
  end
end
