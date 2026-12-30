# `text` on a single line, cut at the end if it is wider than `width`
function _shorten(text, width)
  text = replace(strip(text), r"\s*\n\s*" => " ")
  textwidth(text) <= width && return text
  used = 1 # the ellipsis
  shortened = Iterators.takewhile(text) do char
    used += textwidth(char)
    return used <= width
  end
  return string(shortened..., '…')
end

# The number of states and only the first and the last one, so that long paths and big states
# stay on one line
function _pathsummary(path, width)
  count = length(path) == 1 ? "1 state" : "$(length(path)) states"
  isempty(path) && return count
  context = IOContext(devnull, :limit => true, :compact => true)
  shown(state, width) = _shorten(sprint(show, state; context), width)
  length(path) == 1 && return "$count, $(shown(only(path), width - length(count) - 2))"
  statewidth = max((width - length("$count, from  to ")) ÷ 2, 10)
  return "$count, from $(shown(first(path), statewidth)) to $(shown(last(path), statewidth))"
end

# What the REPL and the notebooks display. `print` and `repr` still have the whole path
function Base.show(
  io::IO,
  ::MIME"text/plain",
  result::Union{AStarResult, AnytimeAStarResult},
)
  print(io, nameof(typeof(result)), ": ", result.status)
  for field in fieldnames(typeof(result))
    field == :status && continue
    label = "  $field: "
    value = getfield(result, field)
    width = displaysize(io)[2] - length(label)
    print(io, '\n', label, field == :path ? _pathsummary(value, width) : value)
  end
  return nothing
end
