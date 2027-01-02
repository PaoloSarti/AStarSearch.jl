using Test
using AStarSearch
using AStarSearchPuzzles
import Aqua
import CommonSolve
import JuliaFormatter
using Random

# How a state is displayed
shown(puzzle, state) = sprint(showstate, puzzle, state)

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
  include("alignment.jl")
  include("hanoi.jl")
  include("knight.jl")
  include("maze.jl")
  include("pancake.jl")
  include("parking.jl")
  include("planning.jl")
  include("puzzle15.jl")
  include("puzzle24.jl")
  include("rover.jl")
  include("rubik.jl")
  include("sokoban.jl")
  include("torus.jl")
end
