using Documenter
using Documenter.Remotes: GitHub

push!(LOAD_PATH, "../src/")
using AStarSearch

makedocs(
  sitename = "AStarSearch.jl",
  format = Documenter.HTML(),
  modules = [AStarSearch],
  authors = "Paolo Sarti and contributors",
  repo = GitHub("PaoloSarti", "AStarSearch.jl"),
  pages = [
    "Home" => "index.md",
    "API Reference" => "api.md",
    "Examples" => [
      "Maze Pathfinding" => "examples/maze.md",
      "15-Puzzle" => "examples/15puzzle.md",
      "24-Puzzle" => "examples/24puzzle.md",
      "Rubik's Cube" => "examples/rubik.md",
      "Torus Puzzle" => "examples/torus.md",
      "Pancake Sorting" => "examples/pancake.md",
      "Four-Peg Tower of Hanoi" => "examples/hanoi.md",
    ],
    "References" => "references.md",
    "Comparison with Node and Python" => "comparison.md",
    "Related Packages" => "related.md",
  ],
)

deploydocs(repo = "github.com/PaoloSarti/AStarSearch.jl")
