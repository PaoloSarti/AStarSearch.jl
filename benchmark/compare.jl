# Compares AStarSearch with Node and Python libraries on the problems in problems.txt, and
# prints the results as Markdown tables. It needs `npm` and `uv`, that install the libraries in
# the `node` and `python` directories, and it doesn't run on Windows.
#
# Usage: julia benchmark/compare.jl [timeout in seconds] [kind of problem]...
#
# Each problem is solved in a new process, one at a time, after a warm up. The time is the median
# of the runs that fit in 2 seconds, or a single run if it is longer. Searches can use a few GB
# of memory.

using Pkg
using Printf

const NODE = joinpath(@__DIR__, "node")
const PYTHON = joinpath(@__DIR__, "python")

environment = mktempdir()
Pkg.activate(environment)
Pkg.develop(PackageSpec(path = dirname(@__DIR__)))
Pkg.add("BenchmarkTools")
Pkg.precompile()
run(Cmd(`npm ci`, dir = NODE))
run(Cmd(`uv sync`, dir = PYTHON))

const JULIA_WORKER = `$(Base.julia_cmd()) --startup-file=no --project=$environment $(joinpath(@__DIR__, "compare_worker.jl"))`
const NODE_WORKER = `node $(joinpath(NODE, "worker.js"))`
const PYTHON_WORKER = `uv run --project $PYTHON python $(joinpath(PYTHON, "worker.py"))`

const LIBRARIES = [
  ("AStarSearch.jl", JULIA_WORKER),
  ("ngraph.path", NODE_WORKER),
  ("a-star", NODE_WORKER),
  ("astar", PYTHON_WORKER),
  ("networkx", PYTHON_WORKER),
]
const TITLES = [
  "AStarSearch.jl",
  "ngraph.path (Node)",
  "a-star (Node)",
  "astar (Python)",
  "networkx (Python)",
]

problemname(kind, data) =
  if kind == "15puzzle"
    "15 puzzle"
  elseif kind == "densegraph"
    "random dense graph, $(data[1]) nodes"
  elseif kind == "squaresgraph"
    "worst-case dense graph, $(data[1]) nodes"
  else
    "$kind $(data[1])"
  end

function formattime(seconds)
  seconds < 1e-3 && return @sprintf("%.0f µs", 1e6seconds)
  seconds < 1 && return @sprintf("%.3g ms", 1e3seconds)
  return @sprintf("%.1f s", seconds)
end

function solve(library, worker, timeout, kind, cost, data)
  # it needs the whole graph in memory
  library == "networkx" && !endswith(kind, "graph") && return nothing
  output = try
    # Without a shell in between, on Linux the peak memory would include the one of this process
    readchomp(`sh -c '"$@"; exit $?' sh $worker $library $timeout $kind $data`)
  catch err
    err isa ProcessFailedException || rethrow()
    return (time = "failed", speed = "", memory = "")
  end
  status, foundcost, expanded, seconds, memory = split(output)
  seconds = parse(Float64, seconds)
  expanded = parse(Int, expanded)
  time = if status == "timeout"
    "> $(round(Int, timeout)) s"
  elseif status == "success" && parse(Int, foundcost) == cost
    formattime(seconds)
  else
    "$(formattime(seconds)) ($status, cost $foundcost)"
  end
  return (;
    time,
    expanded = expanded == 0 ? "" : string(expanded),
    speed = expanded == 0 ? "" : string(round(Int, expanded / seconds)),
    memory = string(round(Int, parse(Int, memory) / 2^20)),
  )
end

function printtable(title, field, names, results)
  println("\n### $title\n")
  println("| Problem | ", join(TITLES, " | "), " |")
  println("|", " --- |"^(length(TITLES) + 1))
  for (name, row) in zip(names, results)
    cells = [isnothing(res) ? "" : get(res, field, "") for res in row]
    println("| $name | ", join(cells, " | "), " |")
  end
  return nothing
end

function compare(timeout, kinds)
  names = String[]
  results = []
  for line in eachline(joinpath(@__DIR__, "problems.txt"))
    startswith(line, "#") && continue
    kind, cost, data... = split(line)
    isempty(kinds) || kind in kinds || continue
    name = problemname(kind, data)
    kind == "15puzzle" && (name *= ", $cost moves")
    row = map(LIBRARIES) do (library, worker)
      println(stderr, "$name with $library")
      return solve(library, worker, timeout, kind, parse(Int, cost), data)
    end
    push!(names, name)
    push!(results, row)
  end

  printtable("Time", :time, names, results)
  printtable("Expanded states", :expanded, names, results)
  printtable("Expanded states per second", :speed, names, results)
  printtable("Peak memory of the process (MB)", :memory, names, results)
  return nothing
end

timeout = isempty(ARGS) ? 30.0 : parse(Float64, ARGS[1])
compare(timeout, ARGS[2:end])
