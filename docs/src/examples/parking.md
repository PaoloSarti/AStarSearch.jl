# Parking Example

A car can't move sideways. To park between two others it has to find a sequence of curves, often in reverse. Its position and its heading are continuous, so the search almost never reaches exactly the same state twice: this example shows how the `key` solves this problem.

![The car goes past the space, then enters in reverse and straightens](./parking.gif)

The path is blue forwards and orange in reverse, and the green area is what the search explored.

!!! tip "Speed"
    `astar` expands about 100,000 states per second: with the default bins it parks along the street after 14,649 of them, in 0.14 s. Most of the time is spent looking for collisions. Measured with Julia 1.13 on a virtual machine with a 2.1 GHz Intel Xeon.

It is in the [puzzles package](../puzzles.md), as `Parking`. The complete code is in two files: [`parking.jl`](https://github.com/PaoloSarti/AStarSearch.jl/blob/main/lib/AStarSearchPuzzles/src/parking.jl) has the puzzle, and [`examples/parking.jl`](https://github.com/PaoloSarti/AStarSearch.jl/blob/main/examples/parking.jl) makes the animations.

## State and Moves

The state is the position of the middle of the rear axle, where the front points to, and the direction of the last move:

```julia
struct Pose
  x::Float64
  y::Float64
  heading::Float64 # in radians
  gear::Int        # 1 forwards, -1 backwards, 0 at the start
end
```

A move is 60 cm long, forwards or backwards. The steering has 5 positions, and the car follows a circle with a radius of at least 5 m, or a straight line:

```julia
function drive(pose, steering, distance)
  (; x, y, heading) = pose
  gear = Int(sign(distance))
  if steering == 0
    return Pose(x + distance * cos(heading), y + distance * sin(heading), heading, gear)
  end
  radius = RADIUS / steering
  next = heading + distance / radius
  return Pose(
    x + radius * (sin(next) - sin(heading)),
    y - radius * (cos(next) - cos(heading)),
    mod2pi(next),
    gear,
  )
end

carmoves(lot, pose) = [
  drive(pose, steering, distance) for distance in (STEP, -STEP) for
  steering in STEERING if canmove(lot, pose, steering, distance)
]
```

`canmove` looks for collisions between rectangles every 20 cm of the move, and keeps the car 10 cm away from the obstacles.

A meter backwards costs as 2 forwards, and each change of direction 2 more. The cost function only receives the two states, so this is why the gear is a part of them:

```julia
movecost(a, b) = STEP * (b.gear < 0 ? 2 : 1) + (a.gear * b.gear < 0 ? 2 : 0)
```

The goal is a small area, because the moves hardly ever arrive in an exact point. The car is parked when it is at most 25 cm and 5 degrees away from it, and `isgoal` checks it.

## Continuous Positions

With the states as their own keys, two positions that are a millimeter apart are different. The search explores both of them, then all the ones after them: on the street it doesn't end in 10 seconds, after about 700,000 states.

So the `key` is the bin of the state: a square of 25 cm, 5 degrees of heading, and the gear.

```julia
function bin(pose, size)
  angles = ceil(Int32, 18 / size)
  return (
    floor(Int32, pose.x / size),
    floor(Int32, pose.y / size),
    mod(round(Int32, pose.heading / 2pi * angles), angles),
    Int32(pose.gear),
  )
end
```

The search only keeps the cheapest state that it finds in each bin. The states are still the exact positions, so the path is one that the car can really follow: it doesn't jump between the centers of the bins, as it would on a grid.

This is the idea of the Hybrid A\* algorithm, made for a self-driving car by [Dolgov et al. (2008)](https://cdn.aaai.org/Workshops/2008/WS-08-10/WS08-10-006.pdf). Their algorithm also has a heuristic that knows the obstacles, tries to go directly to the goal with a curve, and makes the path smooth at the end.

!!! warning "The path isn't always the best one"
    
    The states of a bin aren't equivalent, as a custom `key` [should ensure](@ref "Custom Keys"). One that is thrown away could be the only one that gets through a narrow space. So no algorithm guarantees the best path here, not even with an optimistic heuristic, and a `:nopath` doesn't prove that there isn't any. For the same reason the `bound` of [`anytime_astar`](@ref) isn't reliable.

## Heuristic

The car needs at least the distance in a straight line, and at least the curve to turn towards the final heading. The heuristic is the longest of the two:

```julia
function parkingheuristic(pose, goal)
  straight = hypot(pose.x - goal.x, pose.y - goal.y) - NEAR
  curve = RADIUS * (turn(pose, goal) - ALIGNED)
  return max(straight, curve, 0.0)
end
```

It is optimistic and consistent, but weak: it doesn't know the obstacles, nor that the car has to go in reverse. On the street it only saves 22% of the states, so a `weight` helps more.

## Solving the Puzzle

```julia
using AStarSearch, AStarSearchPuzzles

puzzle = Parking()
result = solve(puzzle; weight = 2)
moves(puzzle, result.path) # ["forward, right", ..., "backward, left", "forward, right"]
```

`showstate` draws it with a character every 50 cm, and a row every meter. `@` is the car, with an arrow on its front, and `X` the goal:

```julia
showstate(puzzle, puzzle.start)
# ......########........########.....................
# ......########........########.....................
# ...................................................
# .@@@@@@@>..........................................
# .@@@@@@@>..........................................
# ...................................................
# ..########..########..XXXXXXXX..########..########.
# ..########..########..XXXXXXXX..########..########.
```

There is also a garage to enter in reverse, and you can make your own lot:

```julia
using AStarSearchPuzzles.ParkingPuzzle: Box, Lot, Pose, garage

solve(garage())

lot = Lot(14, 8, [Box(7, 1.5), Box(9, 6.5, 1, 1)]) # a parked car and a square pillar
solve(Parking(lot, Pose(1.5, 6, 0), Pose(9.5, 4, 0)))
```

![The car goes past the free space of a garage and enters it in reverse](./garage.gif)

## Size of the Bins

Smaller bins throw away fewer good paths, but there are more of them. These are the results along the street:

| Bins    | `weight` | Cost | Changes of direction | States expanded | Time   |
|:------- |:-------- |:---- |:-------------------- |:--------------- |:------ |
| 50 cm   | 1        | 41.8 | 5                    | 2,172           | 0.02 s |
| 50 cm   | 2        | 41.8 | 5                    | 1,773           | 0.02 s |
| 25 cm   | 1        | 32.6 | 4                    | 14,649          | 0.14 s |
| 25 cm   | 2        | 30.4 | 2                    | 7,468           | 0.07 s |
| 12.5 cm | 1        | 28.6 | 2                    | 67,033          | 0.66 s |
| 12.5 cm | 2        | 28.6 | 2                    | 35,869          | 0.37 s |
| 6.25 cm | 1        | 28.6 | 2                    | 266,685         | 3.5 s  |
| 6.25 cm | 2        | 26.8 | 2                    | 105,762         | 1.5 s  |

In the garage, with bins of 50 cm no path is found at all. A `weight` usually makes the path more expensive, but here it is sometimes cheaper: it changes which state is kept in each bin, and this matters more than the order of the search.

To choose the size of the bins with `street(; bin = 0.125)`, or with the same argument of `Parking`:

```julia
using AStarSearchPuzzles.ParkingPuzzle: street

solve(street(; bin = 0.125); weight = 2)
```

## Other Algorithms

[`anytime_astar`](@ref) and [`parallel_astar`](@ref) work as they are. The path of the second one can change each time, because the first state to arrive in a bin depends on the threads: in 100 runs along the street its cost went from 28.6 to 39.6, and 4 of them didn't find any path. With bins of 12.5 cm, all of 50 runs found one that costs 28.6 to 30.4. With bins of 6.25 cm and 4 threads it takes 0.8 s instead of 3.5 s.

[`idastar`](@ref) is a bad fit, because there are too many paths to the same bins: it doesn't end in 5 seconds. [`bidirectional_astar`](@ref) can't be used, because it needs a goal that is a single state.
