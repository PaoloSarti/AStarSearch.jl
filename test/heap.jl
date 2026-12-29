@testset "Open heap" begin
  using AStarSearch: OpenEntry, OpenHeap, heapfirst, heapify!, heappop!, heappush!

  # The same operations on the heap and on a plain vector must give the same entries
  function check(rng, ::Type{TCost}, operations) where {TCost}
    Entry = OpenEntry{TCost, TCost}
    heap = OpenHeap{Entry}()
    reference = Entry[]
    # few different costs, to have many ties. The index makes each entry unique
    entry(i) = Entry(rand(rng, 1:9), rand(rng, 1:9), i)
    key(e) = (e.f, -e.g)
    function popsfirst()
      next = rand(rng, Bool) ? heapfirst(heap) : nothing
      popped = heappop!(heap)
      isnothing(next) || next == popped || return false
      isfirst = key(popped) == minimum(key, reference)
      known = findfirst(e -> e.index == popped.index, reference)
      isnothing(known) && return false
      deleteat!(reference, known)
      return isfirst && isempty(heap) == isempty(reference)
    end

    correct = isempty(heap)
    for i = 1:operations
      if i % 100 == 0
        # like `anytime_astar` at each round, possibly just after removing an entry
        reference = [entry(1000i + j) for j = 1:rand(rng, 0:30)]
        copy!(heap.entries, reference)
        heapify!(heap)
      elseif isempty(reference) || rand(rng) < 0.5
        push!(reference, entry(i))
        heappush!(heap, reference[end])
      else
        correct &= popsfirst()
      end
    end
    while !isempty(reference)
      correct &= popsfirst()
    end
    return correct && isempty(heap)
  end

  for TCost in (Int64, Float64, Rational{Int64}, BigInt)
    @test check(MersenneTwister(1), TCost, 5000)
  end
end
