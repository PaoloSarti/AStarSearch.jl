using Test
using AStarSearch
import Aqua
import JuliaFormatter
using Random

const ROOT = dirname(@__DIR__)

# A compact 15 puzzle board, used to test the parallel searches. It doesn't need the package it is in
include(joinpath(ROOT, "lib", "AStarSearchPuzzles", "src", "packedboard.jl"))

julia_files(dir) = filter(endswith(".jl"), readdir(joinpath(ROOT, dir); join = true))

@testset "AStar" begin
  @test JuliaFormatter.format(
    mapreduce(julia_files, vcat, ["src", "test", "examples", "benchmark", "docs", "hooks"]),
    indent = 2,
    whitespace_typedefs = true,
    whitespace_ops_in_indices = true,
    remove_extra_newlines = true,
    always_use_return = true,
    whitespace_in_kwargs = true,
    trailing_comma = true,
  )

  Aqua.test_all(AStarSearch)

  include("heap.jl")
  include("state_index.jl")
  include("reachnumber.jl")
  include("maze.jl")
  include("15puzzle.jl")
  include("collatz.jl")
  include("no_path.jl")
  include("correctness.jl")
  include("parallel_astar.jl")
  include("idastar.jl")
  include("parallel_idastar.jl")
  include("memory_bounded_astar.jl")
  include("disk_astar.jl")
  include("weighted.jl")
  include("upperbound.jl")
  include("anytime_astar.jl")
  include("bidirectional_astar.jl")
  include("show.jl")
  include("pattern_database.jl")
  include("torus.jl")
  include("24puzzle.jl")
  include("rubik.jl")
  include("pancake.jl")
  include("alignment.jl")
  include("rover.jl")
  include("planning.jl")
  include("type_stability.jl")
end
