# Pre-commit hook: run the tests of both packages and require every line of their src/ to be covered.

import Pkg

const ROOT = dirname(@__DIR__)

Pkg.activate(@__DIR__; io = devnull)
Pkg.instantiate()

using CoverageTools

# Run the tests of the package in this folder, and return the lines that they don't cover
function missedlines(folder)
  src = joinpath(folder, "src")
  tracefile = tempname() * ".info"
  Pkg.activate(folder; io = devnull)
  # The puzzles are tested with this version of AStarSearch, not with the released one. From Julia
  # 1.11 the [sources] in Project.toml are enough
  if folder != ROOT && VERSION < v"1.11"
    Pkg.develop(; path = ROOT, io = devnull)
  end
  # Only track the package itself: tracking the dependencies too makes the tests much slower.
  try
    Pkg.test(
      julia_args = ["--code-coverage=$tracefile", "--code-coverage=@$src", "--threads=4"],
    )
  catch err
    err isa Pkg.Types.PkgError || rethrow()
    println(stderr, err.msg)
    exit(1)
  end

  tracked = Dict(realpath(c.filename) => c for c in LCOV.readfile(tracefile))
  rm(tracefile)

  missed = String[]
  for file in filter(endswith(".jl"), readdir(src; join = true))
    path = realpath(file)
    counts = haskey(tracked, path) ? tracked[path].coverage : CoverageTools.CovCount[]
    # Functions that are never called are absent from the trace: this marks their lines as missed.
    coverage = FileCoverage(path, read(path, String), counts)
    CoverageTools.amend_coverage_from_src!(coverage)
    for (line, count) in enumerate(coverage.coverage)
      count == 0 && push!(missed, "$(relpath(path, realpath(ROOT))):$line")
    end
  end
  return missed
end

missed = mapreduce(missedlines, vcat, [ROOT, joinpath(ROOT, "lib", "AStarSearchPuzzles")])

if !isempty(missed)
  println(stderr, "Coverage of src/ is below 100%. Lines not covered by the tests:")
  foreach(line -> println(stderr, "  ", line), missed)
  exit(1)
end
println("Coverage of src/ is 100%")
