using Test
using AStarSearch
using AStarSearchPuzzles
import Aqua
import CommonSolve
import JuliaFormatter
using Random

@testset "AStarSearchPuzzles" begin
  root = dirname(@__DIR__)
  files = [
    joinpath(root, folder, file) for folder in ("src", "test") for
    file in readdir(joinpath(root, folder)) if endswith(file, ".jl")
  ]
  # the same style as AStarSearch.jl
  @test JuliaFormatter.format(
    files,
    indent = 2,
    whitespace_typedefs = true,
    whitespace_ops_in_indices = true,
    remove_extra_newlines = true,
    always_use_return = true,
    whitespace_in_kwargs = true,
    trailing_comma = true,
  )

  Aqua.test_all(AStarSearchPuzzles)

  include("puzzle.jl")
  include("hanoi.jl")
  include("sokoban.jl")
  include("puzzle15.jl")
end
