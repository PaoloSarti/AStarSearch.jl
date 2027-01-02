using Documenter
using Documenter.Remotes: GitHub

push!(LOAD_PATH, "../src/")
push!(LOAD_PATH, joinpath(dirname(@__DIR__), "lib"))
using AStarSearch
using AStarSearchPuzzles

makedocs(
  sitename = "AStarSearch.jl",
  # the logo is found by its name, src/assets/logo.svg and logo-dark.svg
  format = Documenter.HTML(assets = ["assets/favicon.ico"]),
  modules = [AStarSearch, AStarSearchPuzzles],
  authors = "Paolo Sarti and contributors",
  repo = GitHub("PaoloSarti", "AStarSearch.jl"),
  pages = [
    "Home" => "index.md",
    "Guide" => [
      "Defining a Problem" => "problem.md",
      "Choosing an Algorithm" => "algorithms.md",
      "Heuristics" => "heuristics.md",
    ],
    "Examples" => [
      "Puzzles Package" => "puzzles.md",
      "Knight Moves" => "examples/knight.md",
      "Maze Pathfinding" => "examples/maze.md",
      "15-Puzzle" => "examples/15puzzle.md",
      "24-Puzzle" => "examples/24puzzle.md",
      "Rubik's Cube" => "examples/rubik.md",
      "Torus Puzzle" => "examples/torus.md",
      "Pancake Sorting" => "examples/pancake.md",
      "Four-Peg Tower of Hanoi" => "examples/hanoi.md",
      "Sokoban" => "examples/sokoban.md",
      "Sequence Alignment" => "examples/alignment.md",
      "Path Smoothing" => "examples/smoothing.md",
      "Parking a Car" => "examples/parking.md",
      "Planning" => "examples/planning.md",
    ],
    "Speed" => "speed.md",
    "Comparison with Node and Python" => "comparison.md",
    "API Reference" => "api.md",
    "References" => "references.md",
    "Related Packages" => "related.md",
  ],
)

deploydocs(repo = "github.com/PaoloSarti/AStarSearch.jl")
