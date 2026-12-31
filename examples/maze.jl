# Image of the solution of a random maze. The puzzle is in AStarSearchPuzzles

using AStarSearch
using AStarSearchPuzzles
using CairoMakie

function drawsolution(filename, puzzle::Maze)
  # 0 for the passages, 1 for the walls and 2 for the path
  colors = Int8.(puzzle.walls)
  colors[solve(puzzle).path] .= 2

  figure = Figure()
  axis = Axis(
    figure[1, 1];
    title = "Maze Solution",
    xticksvisible = false,
    yticksvisible = false,
  )
  heatmap!(axis, colors'; colormap = :winter, interpolate = false)
  return save(filename, figure)
end

# julia --project=examples examples/maze.jl
if abspath(PROGRAM_FILE) == @__FILE__
  drawsolution("solved_maze.png", Maze(100, 100))
end
