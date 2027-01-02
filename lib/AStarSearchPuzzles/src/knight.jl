# Knight moves
#
# The fewest moves that a knight needs to go from a square to another one, on an infinite chessboard.
# It is the quick start of AStarSearch.jl: the squares don't exist before the search reaches them.

module KnightPuzzle

import ..AStarSearchPuzzles: Puzzle, goal, heuristic, moves, neighbours, showstate, start

"""
    Knight(start, goal)

Move a knight from a square to another one, on an infinite chessboard. The squares are pairs of
integers, also negative ones.

A state is the square of the knight, `(x, y)`, and a move is how much the two coordinates change, such
as `(1, -2)`. In the text `@` is the knight and `X` the goal, with `x` that grows to the right and `y`
upwards. Only the coordinates are displayed if the squares are too far to fit in 100 columns or rows.
"""
struct Knight <: Puzzle
  start::Tuple{Int, Int}
  goal::Tuple{Int, Int}
end

# ---- Moves ----

const MOVES = [(1, 2), (2, 1), (2, -1), (1, -2), (-1, -2), (-2, -1), (-2, 1), (-1, 2)]

knightmoves((x, y)) = [(x + dx, y + dy) for (dx, dy) in MOVES]

# ---- Heuristic ----

# Each move covers at most 2 squares in a direction, and 3 in total
function knightheuristic((x, y), (goalx, goaly))
  dx, dy = abs(goalx - x), abs(goaly - y)
  return max(cld(dx, 2), cld(dy, 2), cld(dx + dy, 3))
end

# ---- Puzzle ----

start(puzzle::Knight) = puzzle.start
goal(puzzle::Knight) = puzzle.goal
neighbours(::Knight, square) = knightmoves(square)
heuristic(::Knight) = knightheuristic

moves(::Knight, path) = [b .- a for (a, b) in zip(path, path[2:end])]

const MAXSHOWN = 100

# The smallest part of the chessboard with the start, the goal and the knight
function showstate(io::IO, puzzle::Knight, square)
  squares = (puzzle.start, puzzle.goal, square)
  left, right = extrema(first, squares)
  bottom, top = extrema(last, squares)
  max(right - left, top - bottom) < MAXSHOWN || return print(io, square)
  lines = map(top:-1:bottom) do y
    return join((x, y) == square ? '@' : (x, y) == puzzle.goal ? 'X' : '.' for x = left:right)
  end
  return print(io, join(lines, "\n"))
end

end # module
