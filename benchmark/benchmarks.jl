using Pkg
tempdir = mktempdir()
Pkg.activate(tempdir)
Pkg.develop(PackageSpec(path = joinpath(@__DIR__, "..")))
Pkg.add(["BenchmarkTools", "PkgBenchmark"])
Pkg.resolve()

using BenchmarkTools

const SUITE = BenchmarkGroup()

SUITE["collatz"] = include("collatz.jl")
SUITE["15puzzle"] = include("15puzzle.jl")
SUITE["densegraph"] = include("densegraph.jl")
SUITE["pancake"] = include("pancake.jl")
SUITE["hanoi"] = include("hanoi.jl")
SUITE["24puzzle"] = include("24puzzle.jl")
SUITE["rubik"] = include("rubik.jl")
SUITE["sokoban"] = include("sokoban.jl")
SUITE["alignment"] = include("alignment.jl")
