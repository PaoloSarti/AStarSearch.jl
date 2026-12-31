# The whole board of a 15 puzzle in a single UInt64, 4 bits for each cell. The tests and the benchmarks
# of AStarSearch.jl include this file too, so it can't use the rest of the package
module PackedBoard

# cells are numbered by row from 0 to 15
tile(board::UInt64, cell) = (board >> 4cell) % Int & 0xf

pack(table) =
  sum(UInt64(table[row + 1, col + 1]) << 4(4row + col) for row = 0:3 for col = 0:3)

function emptycell(board::UInt64)
  cell = 0
  while tile(board, cell) != 0
    cell += 1
  end
  return cell
end

function neighbours(board::UInt64)
  empty = emptycell(board)
  row, col = divrem(empty, 4)
  # the tile in `cell` goes to the empty cell, whose bits are all 0
  function move(cell)
    moved = UInt64(tile(board, cell))
    return board - (moved << 4cell) + (moved << 4empty)
  end
  states = UInt64[]
  sizehint!(states, 4)
  row > 0 && push!(states, move(empty - 4))
  row < 3 && push!(states, move(empty + 4))
  col > 0 && push!(states, move(empty - 1))
  col < 3 && push!(states, move(empty + 1))
  return states
end

# Manhattan distance, plus 2 for each pair of neighbour tiles that have to be swapped
function heuristic(board::UInt64, goal)
  distance = 0
  for cell = 0:15
    t = tile(board, cell)
    t == 0 && continue
    row, col = divrem(cell, 4)
    goalrow, goalcol = divrem(t - 1, 4)
    distance += abs(row - goalrow) + abs(col - goalcol)
    if row < 3 && col < 3
      if t == cell + 5 && tile(board, cell + 4) == cell + 1
        distance += 2
      end
      if t == cell + 2 && tile(board, cell + 1) == cell + 1
        distance += 2
      end
    end
  end
  return distance
end

# Moves needed along a row or a column with these 4 tiles: the distance of each tile from its
# goal position in that direction, plus 2 for each tile that has to leave the line to let the
# others pass. `goalof(tile)` returns the goal line of a tile and its goal position in that line.
function linecost(goalof, line, tiles)
  distance = 0
  goals = Int[] # goal positions of the tiles that are already in their goal line
  ordered = Int[] # for each one of them, how many can stay up to there, itself included
  for (i, t) in enumerate(tiles)
    t == 0 && continue
    goalline, goal = goalof(t)
    distance += abs(i - 1 - goal)
    if goalline == line
      stay = maximum(ordered[goals .< goal]; init = 0) + 1
      push!(goals, goal)
      push!(ordered, stay)
    end
  end
  return distance + 2(length(goals) - maximum(ordered; init = 0))
end

# A line has only 2^16 possible values: compute all the costs once
linecosts(goalof) = [
  UInt8(linecost(goalof, line, [(tiles >> 4i) & 0xf for i = 0:3])) for
  tiles = 0:0xffff, line = 0:3
]

rowgoal(tile) = divrem(tile - 1, 4)
columngoal(tile) = reverse(rowgoal(tile))

const ROWCOSTS = linecosts(rowgoal)
const COLUMNCOSTS = linecosts(columngoal)

rowtiles(board::UInt64, row) = (board >> 16row) % Int & 0xffff

function columntiles(board::UInt64, col)
  tiles = (board >> 4col) & 0x000f000f000f000f
  tiles |= tiles >> 12
  return (tiles & 0xff | (tiles >> 24) & 0xff00) % Int
end

# Manhattan distance, plus 2 for each tile that has to leave its goal row or column to let
# others pass (linear conflict)
function linearconflict(board::UInt64, goal)
  distance = 0
  for line = 0:3
    distance += ROWCOSTS[rowtiles(board, line) + 1, line + 1]
    distance += COLUMNCOSTS[columntiles(board, line) + 1, line + 1]
  end
  return distance
end

end # module
