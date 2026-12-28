# Pre-commit hook: rebuild the documentation in docs/build.

import Pkg

const ROOT = dirname(@__DIR__)

Pkg.activate(ROOT; io = devnull)
Pkg.instantiate()
Pkg.activate(joinpath(ROOT, "docs"); io = devnull)
Pkg.instantiate()

# Makes this checkout of AStarSearch loadable without adding it to docs/Project.toml.
push!(LOAD_PATH, ROOT)

include(joinpath(ROOT, "docs", "make.jl"))
