module FifteenPuzzle

using Random
import ..AStarSearchPuzzles: Puzzle, goal, heuristic, moves, neighbours, start
import ..PackedBoard

const GOAL = PackedBoard.pack([1 2 3 4; 5 6 7 8; 9 10 11 12; 13 14 15 0])

"""
    Puzzle15(table::AbstractMatrix)
    Puzzle15(shuffles::Integer; rng = Random.default_rng())

The 15 puzzle: 15 tiles in a 4x4 board, that can slide in the empty cell until they are in order.
The empty cell is 0.

The board can be a matrix, or the solved one after some random moves. After about 200 of them it is
usually solved in less than a second, after 1000 it can take much longer.

The states are boards packed in a `UInt64`, and the heuristic is the linear conflict. A move is the
number of the tile that slides.

```julia
puzzle = Puzzle15([1 2 3 4; 5 7 11 8; 9 6 0 12; 13 10 14 15])
moves(puzzle, solve(puzzle).path)
```
"""
struct Puzzle15 <: Puzzle
  board::UInt64
  # a number alone would be ambiguous: the shuffles or a packed board
  global packedpuzzle(board::UInt64) = new(board)
end

function Puzzle15(table::AbstractMatrix)
  size(table) == (4, 4) && sort(vec(table)) == 0:15 ||
    throw(ArgumentError("expected a 4x4 matrix with the numbers from 0 to 15"))
  issolvable(table) || throw(ArgumentError("this board can't be solved"))
  return packedpuzzle(PackedBoard.pack(table))
end

function Puzzle15(shuffles::Integer; rng = Random.default_rng())
  board = GOAL
  for _ = 1:shuffles
    board = rand(rng, PackedBoard.neighbours(board))
  end
  return packedpuzzle(board)
end

# Half of the boards can't be solved, and the search would try all the others before giving up.
# Moving a tile by a column doesn't change the order of the tiles, moving it by a row makes it pass
# 3 others: the parity of the pairs in the wrong order changes together with the row of the empty cell
function issolvable(table)
  tiles = [Int(table[row, col]) for row = 1:4 for col = 1:4]
  row = cld(findfirst(==(0), tiles), 4)
  filter!(!=(0), tiles)
  wrong = count(tiles[i] > tiles[j] for j = 2:15 for i = 1:(j - 1))
  return iseven(wrong + 4 - row)
end

start(puzzle::Puzzle15) = puzzle.board
goal(::Puzzle15) = GOAL
neighbours(::Puzzle15, board) = PackedBoard.neighbours(board)
heuristic(::Puzzle15) = PackedBoard.linearconflict

# the tile that slides goes where the empty cell was
moves(::Puzzle15, path) =
  [PackedBoard.tile(b, PackedBoard.emptycell(a)) for (a, b) in zip(path, path[2:end])]

function Base.show(io::IO, ::MIME"text/plain", puzzle::Puzzle15)
  print(io, "15 puzzle:")
  for row = 0:3
    print(io, "\n")
    for col = 0:3
      tile = PackedBoard.tile(puzzle.board, 4row + col)
      print(io, lpad(tile == 0 ? "" : tile, 3))
    end
  end
  return nothing
end

end # module
