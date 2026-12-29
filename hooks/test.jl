# Pre-commit hook: run the test suite and require every line of src/ to be covered.

import Pkg

const ROOT = dirname(@__DIR__)
const SRC = joinpath(ROOT, "src")

Pkg.activate(@__DIR__; io = devnull)
Pkg.instantiate()

using CoverageTools

tracefile = tempname() * ".info"

# Only track the package itself: tracking the dependencies too makes the tests much slower.
Pkg.activate(ROOT; io = devnull)
try
  Pkg.test(
    julia_args = ["--code-coverage=$tracefile", "--code-coverage=@$SRC", "--threads=4"],
  )
catch err
  err isa Pkg.Types.PkgError || rethrow()
  println(stderr, err.msg)
  exit(1)
end

tracked = Dict(realpath(c.filename) => c for c in LCOV.readfile(tracefile))
rm(tracefile)

missed = String[]
for file in filter(endswith(".jl"), readdir(SRC; join = true))
  path = realpath(file)
  counts = haskey(tracked, path) ? tracked[path].coverage : CoverageTools.CovCount[]
  # Functions that are never called are absent from the trace: this marks their lines as missed.
  coverage = FileCoverage(path, read(path, String), counts)
  CoverageTools.amend_coverage_from_src!(coverage)
  for (line, count) in enumerate(coverage.coverage)
    count == 0 && push!(missed, "$(relpath(path, realpath(ROOT))):$line")
  end
end

if !isempty(missed)
  println(stderr, "Coverage of src/ is below 100%. Lines not covered by the tests:")
  foreach(line -> println(stderr, "  ", line), missed)
  exit(1)
end
println("Coverage of src/ is 100%")
