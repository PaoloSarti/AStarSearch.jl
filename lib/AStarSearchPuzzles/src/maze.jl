# Maze
#
# The simplest example: find the exit of a maze on a grid, where the heuristic is the distance without
# the walls.

module MazePuzzle

using Random
import ..AStarSearchPuzzles: Puzzle
import ..AStarSearchPuzzles: goal, heuristic, moves, neighbours, showstate, start

const UP = CartesianIndex(-1, 0)
const DOWN = CartesianIndex(1, 0)
const LEFT = CartesianIndex(0, -1)
const RIGHT = CartesianIndex(0, 1)
const DIRECTIONS = [UP, DOWN, LEFT, RIGHT]

"""
    Maze(walls::AbstractMatrix{Bool}, start, goal)
    Maze(rows::Integer, columns::Integer; rng = Random.default_rng())

Find the shortest path in a maze. The walls are the `true` elements of a matrix, while `start` and `goal`
are the `CartesianIndex` of two places without a wall. With only the numbers of rows and columns the maze
is random, and goes from a corner to the opposite one.

A state is the `CartesianIndex` of a place. A move is `"up"`, `"down"`, `"left"` or `"right"`. In the
text `#` is a wall, `@` the state and `X` the goal, and
`AStarSearchPuzzles.MazePuzzle.showpath(puzzle, path)` prints a whole path.
"""
struct Maze <: Puzzle
  walls::BitMatrix
  start::CartesianIndex{2}
  goal::CartesianIndex{2}

  function Maze(walls::AbstractMatrix{Bool}, start, goal)
    for place in (start, goal)
      checkbounds(Bool, walls, place) && !walls[place] ||
        throw(ArgumentError("the start and the goal can't be in a wall or out of the maze"))
    end
    return new(walls, start, goal)
  end
end

# ---- Moves ----

function mazeneighbours(walls, place)
  res = CartesianIndex{2}[]
  for direction in DIRECTIONS
    next = place + direction
    if checkbounds(Bool, walls, next) && !walls[next]
      push!(res, next)
    end
  end
  return res
end

# ---- Heuristic ----

manhattan(a, b) = abs(a[1] - b[1]) + abs(a[2] - b[2])

# ---- Random mazes ----

# Walk at random between the cells, that are in the even rows and columns, and open the wall between
# two of them. When all the cells around are already visited, go back to the previous one
function Maze(rows::Integer, columns::Integer; rng = Random.default_rng())
  rows > 0 && columns > 0 || throw(ArgumentError("the maze needs at least a cell"))
  visited = falses(rows, columns)
  walls = trues(2rows + 1, 2columns + 1)
  trail = [CartesianIndex(rand(rng, 1:rows), rand(rng, 1:columns))]
  while !isempty(trail)
    cell = last(trail)
    visited[cell] = true
    walls[2cell] = false
    around = mazeneighbours(visited, cell)
    if isempty(around)
      pop!(trail)
    else
      next = rand(rng, around)
      walls[cell + next] = false # it is halfway between 2cell and 2next
      push!(trail, next)
    end
  end
  return Maze(walls, CartesianIndex(2, 2), CartesianIndex(2rows, 2columns))
end

# ---- Puzzle ----

start(puzzle::Maze) = puzzle.start
goal(puzzle::Maze) = puzzle.goal
neighbours(puzzle::Maze, place) = mazeneighbours(puzzle.walls, place)
heuristic(::Maze) = manhattan

const MOVENAMES = Dict(UP => "up", DOWN => "down", LEFT => "left", RIGHT => "right")
moves(::Maze, path) = [MOVENAMES[b - a] for (a, b) in zip(path, path[2:end])]

function drawmaze(io::IO, puzzle::Maze, places, mark)
  characters = map(wall -> wall ? '#' : ' ', puzzle.walls)
  characters[puzzle.goal] = 'X'
  characters[places] .= mark
  return print(io, join(map(join, eachrow(characters)), "\n"))
end

showstate(io::IO, puzzle::Maze, place) = drawmaze(io, puzzle, [place], '@')

showpath(io::IO, puzzle::Maze, path) = drawmaze(io, puzzle, path, '*')

function showpath(puzzle::Maze, path)
  showpath(stdout, puzzle, path)
  return println()
end

end # module
