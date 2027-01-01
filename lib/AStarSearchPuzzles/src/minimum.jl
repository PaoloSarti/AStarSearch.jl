# Lowest point of an unknown function
#
# A drone looks for a low enough point of a terrain that nobody has mapped, in any number of
# dimensions. It starts with long steps, and around the best points it continues with shorter ones, on
# a finer grid. All the points compete in the same open set, so a region that looked good is left as
# soon as another one is more promising.
#
# The cost is real: the distance that is traveled, plus a pause for each measure. The pause makes short
# steps expensive, so a region that was already explored a lot is less and less interesting.

module MinimumPuzzle

import ..AStarSearchPuzzles: Puzzle
import ..AStarSearchPuzzles: goal, heuristic, moves, neighbours, options, showstate, start

# The point is in integers, as a multiple of the shortest step from the start: the sums of decimal
# positions wouldn't always give the same number for the same place
struct Sample{N}
  cell::NTuple{N, Int}
  # 1 for the longest steps, each level halves them
  level::Int
end

# All the directions in a grid, with or without the diagonals
function griddirections(::Val{N}, diagonals) where {N}
  # with many dimensions the diagonals are too many even to be listed
  diagonals ||
    return [ntuple(i -> i == axis ? side : 0, N) for axis = 1:N for side in (-1, 1)]
  return filter(
    d -> any(!=(0), d),
    vec(collect(Iterators.product(ntuple(_ -> -1:1, N)...))),
  )
end

"""
    Minimum(f, lower, upper; target, start, slope, step, levels = 6, pause = step / 10,
            travel = true, detail = 0.3, evaluations = Inf, diagonals)

A drone that looks for a point where `f` is at most `target`, between the corners `lower` and `upper`,
without knowing anything else about `f`. `f` takes a point, a tuple with a number for each dimension,
and returns a number. Where it is `Inf` or `NaN` the drone can't go.

  - `start`: where the drone is at the beginning, by default in the middle
  - `step`: the longest step, by default an eighth of the longest side
  - `levels`: how many lengths a step can have, each one is half of the previous one
  - `pause`: the cost to stop and measure `f`, in the same unit as the distances
  - `travel`: whether moving has a cost. Without it the search is a greedy best-first one: the next point to
    explore is the lowest one, wherever it is, corrected by `detail`, and `slope` and `pause` aren't
    used. The cost of the path is 0, and there is no guarantee on its length
  - `detail`: how much the greedy search prefers the points reached with long steps, so that it doesn't refine
    the same valley forever. It is a fraction of the difference between the start and the target: a
    point reached with the shortest steps counts as higher by nearly this much, one with half of the
    longest step by half of it. With 0 only the value matters: often it is faster, but it gets stuck
    more easily with many valleys
  - `slope`: how much `f` changes at most in a unit of distance. By default it is a low guess, that prefers
    few measures to a short path: a tenth of the average slope from the start to the target, if they
    were as far as the opposite corners of the field
  - `evaluations`: how many points can be measured, after that the search ends with `:nopath`
  - `diagonals`: whether the drone also moves diagonally, by default up to 3 dimensions: there are `3^n - 1`
    directions with them and `2n` without

The cost of a path is the distance plus the pauses. With the real `slope`, or a higher one, the heuristic
is optimistic, so `astar` finds the cheapest path of the grid to a low enough point. With a lower one it
usually measures fewer points: if it is `w` times too low, the cost is at most `w` times the best.

If the target isn't reached, the path goes to the lowest point that was explored, or to the best one after
the correction by `detail` in the greedy search. To get as low as
possible use a target that can't be reached, with a limit: `evaluations`, or the `timeout` of `solve`.

The path is the way to go once the point is known. A drone that has to fly to each point to measure it
travels much more, because the search jumps between regions that are far from each other.

The algorithms that also search backwards from the goal can't be used, because its position is unknown.

`AStarSearchPuzzles.MinimumPuzzle.position(puzzle, state)` is the point of a state and
`AStarSearchPuzzles.MinimumPuzzle.measure(puzzle, state)` its value, kept in the puzzle so that no point
is measured twice. A move is the vector between two points.

```julia
puzzle = Minimum(((x, y),) -> (x^2 + y - 11)^2 + (x + y^2 - 7)^2, (-5, -5), (5, 5); target = 0.1)
result = solve(puzzle)
showstate(puzzle, result.path[end])
```
"""
struct Minimum{N} <: Puzzle
  # Not a parameter: `f` is usually much slower than a dynamic call, and in this way the search is
  # compiled only once for all the functions
  f::Any
  lower::NTuple{N, Float64}
  upper::NTuple{N, Float64}
  start::NTuple{N, Float64}
  target::Float64
  slope::Float64
  step::Float64
  levels::Int
  pause::Float64
  travel::Bool
  detail::Float64
  evaluations::Float64
  directions::Vector{NTuple{N, Int}}
  values::Dict{NTuple{N, Int}, Float64}
  # some algorithms use many threads
  lock::ReentrantLock
end

function Minimum(
  f,
  lower::NTuple{N, Real},
  upper::NTuple{N, Real};
  target,
  start = (lower .+ upper) ./ 2,
  slope = nothing,
  step = maximum(upper .- lower) / 8,
  levels = 6,
  pause = step / 10,
  travel = true,
  detail = 0.3,
  evaluations = Inf,
  diagonals = N <= 3,
) where {N}
  check(condition, message) = condition || throw(ArgumentError(message))
  check(all(lower .< upper), "each lower bound has to be less than the upper one")
  check(all(lower .<= start .<= upper), "the start is out of the bounds")
  check(isfinite(target), "the target has to be a finite number")
  check(isnothing(slope) || slope > 0, "the slope has to be positive")
  check(step > 0, "the step has to be positive")
  check(1 <= levels <= 32, "the levels have to be between 1 and 32")
  check(pause >= 0, "the pause can't be negative")
  check(detail >= 0, "the detail can't be negative")

  value = Float64(f(Float64.(start)))
  check(isfinite(value), "the function has to be a finite number at the start")
  if isnothing(slope)
    slope = value > target ? (value - target) / 10hypot((upper .- lower)...) : 1.0
  end
  return Minimum{N}(
    f,
    lower,
    upper,
    start,
    target,
    slope,
    step,
    levels,
    pause,
    travel,
    detail,
    evaluations,
    griddirections(Val(N), diagonals),
    Dict(ntuple(_ -> 0, N) => value),
    ReentrantLock(),
  )
end

# The length of a step of 1 in the integer coordinates
shortest(puzzle) = puzzle.step / 2^(puzzle.levels - 1)

position(puzzle::Minimum, sample) = puzzle.start .+ shortest(puzzle) .* sample.cell

function measure(puzzle::Minimum, sample)
  known = lock(() -> get(puzzle.values, sample.cell, nothing), puzzle.lock)
  isnothing(known) || return known
  # without the lock, so that other threads can measure other points
  value = Float64(puzzle.f(position(puzzle, sample)))::Float64
  value = isnan(value) ? Inf : value
  lock(() -> puzzle.values[sample.cell] = value, puzzle.lock)
  return value
end

# Whether the drone can go to a point: there `f` has a value, already known or measured now if there are
# evaluations left
function isreachable(puzzle, sample)
  all(puzzle.lower .<= position(puzzle, sample) .<= puzzle.upper) || return false
  ismeasurable = lock(puzzle.lock) do
    return haskey(puzzle.values, sample.cell) || length(puzzle.values) < puzzle.evaluations
  end
  return ismeasurable && measure(puzzle, sample) < Inf
end

start(::Minimum{N}) where {N} = Sample{N}(ntuple(_ -> 0, N), 1)
goal(puzzle::Minimum) = puzzle.target

# The points around this one, with steps as long as the last one or half of it
function neighbours(puzzle::Minimum{N}, sample) where {N}
  levels = sample.level:min(sample.level + 1, puzzle.levels)
  steps = (
    Sample{N}(2^(puzzle.levels - level) .* d, level) for level in levels for
    d in puzzle.directions
  )
  around = (Sample{N}(sample.cell .+ step.cell, step.level) for step in steps)
  return Iterators.filter(next -> isreachable(puzzle, next), around)
end

# With a cost for the travel: the target is at least as far as it would be by going straight down with the
# maximum slope, and each of the steps to get there, that can't be longer than the longest one, needs a
# pause
function travelheuristic(puzzle)
  longest = puzzle.step * maximum(direction -> hypot(direction...), puzzle.directions)
  factor = (1 + puzzle.pause / longest) / puzzle.slope
  return (sample, target) -> factor * max(0.0, measure(puzzle, sample) - target)
end

# Without it, the value and a price for the level of detail. It isn't a cost, because it depends only on the
# state and not on how it was reached
function greedyheuristic(puzzle)
  price = puzzle.detail * max(0.0, measure(puzzle, start(puzzle)) - puzzle.target)
  return (sample, target) ->
    max(0.0, measure(puzzle, sample) - target) + price * (1 - 2.0^(1 - sample.level))
end

heuristic(puzzle::Minimum) =
  puzzle.travel ? travelheuristic(puzzle) : greedyheuristic(puzzle)

function options(puzzle::Minimum)
  distance(a, b) = shortest(puzzle) * hypot((b.cell .- a.cell)...)
  return (;
    cost = (a, b) -> puzzle.travel ? distance(a, b) + puzzle.pause : 0.0,
    isgoal = (sample, target) -> measure(puzzle, sample) <= target,
  )
end

moves(puzzle::Minimum, path) =
  [shortest(puzzle) .* (b.cell .- a.cell) for (a, b) in zip(path, path[2:end])]

function showstate(io::IO, puzzle::Minimum, sample)
  point = join(round.(position(puzzle, sample); sigdigits = 6), ", ")
  return print(io, "f($point) = ", round(measure(puzzle, sample); sigdigits = 6))
end

end # module
