# AStarSearch.jl Development Goals

## DataStructures.jl Update

  - [ ] Performance evaluation
    
      + Run baseline benchmarks with current version
      + Run benchmarks with DataStructures 1.19
      + Focus on heap/priority queue operations in a_star.jl
      + Document performance changes

  - [ ] Compatibility documentation
    
      + Note any API changes needed
      + Add performance comparison results
      + Update README if needed
      + Consider version bump based on changes

## More puzzles and examples

Each one should come with an example, tests and a documentation page, like the maze and the torus.

  - [ ] 24 puzzle: the 5x5 version of the 15 puzzle, a good fit for pattern database heuristics
  - [ ] Rubik's Cube: also suited to pattern databases, with a compact state and a good `hashfn`
  - [ ] Pancake problem: sort a stack by flipping its top part, with the simple but strong gap heuristic
  - [ ] Rush Hour: sliding cars on a grid, where good heuristics are less obvious
  - [ ] Sokoban: detecting deadlocks (boxes that can't be moved to a goal anymore) matters as much as the heuristic
