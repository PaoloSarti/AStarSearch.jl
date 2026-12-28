// Solves one problem for compare.jl.
// Usage: node worker.js <a-star|ngraph.path> <timeout in seconds> <kind> <data>...
// Prints: status, cost, expanded states, median seconds, peak memory in bytes

import aStar from 'a-star';
import { aStar as ngraphAStar } from 'ngraph.path';

class Timeout extends Error {}

// Each problem has: start, goal, neighbours(state), heuristic(state), cost(from, to)

function collatz([start]) {
  return {
    start,
    goal: 1,
    neighbours: (n) => (n % 2 === 0 ? [n / 2, 3 * n + 1] : [3 * n + 1]),
    heuristic: (n) => Math.floor(Math.log2(n)),
    cost: () => 1,
  };
}

// A board is a string with a character for each cell, by row: 'a' is the empty cell, 'b' is 1...
// It doesn't fit in a number, and a-star needs strings as keys anyway.
const A = 'a'.charCodeAt(0);
const pack = (tiles) => String.fromCharCode(...tiles.map((tile) => A + tile));

// distance of each tile from its goal, by 16 * cell + tile
const DISTANCES = new Uint8Array(256);
for (let cell = 0; cell < 16; cell++) {
  for (let tile = 1; tile < 16; tile++) {
    const rows = Math.abs((cell >> 2) - ((tile - 1) >> 2));
    const cols = Math.abs((cell & 3) - ((tile - 1) & 3));
    DISTANCES[16 * cell + tile] = rows + cols;
  }
}

function swapCells(board, i, j) {
  if (i > j) [i, j] = [j, i];
  return board.slice(0, i) + board[j] + board.slice(i + 1, j) + board[i] + board.slice(j + 1);
}

function puzzleNeighbours(board) {
  const empty = board.indexOf('a');
  const col = empty & 3;
  const boards = [];
  if (empty >= 4) boards.push(swapCells(board, empty, empty - 4));
  if (empty < 12) boards.push(swapCells(board, empty, empty + 4));
  if (col > 0) boards.push(swapCells(board, empty, empty - 1));
  if (col < 3) boards.push(swapCells(board, empty, empty + 1));
  return boards;
}

// Manhattan distance, plus 2 for each pair of neighbour tiles that have to be swapped
function puzzleHeuristic(board) {
  let distance = 0;
  for (let cell = 0; cell < 16; cell++) {
    const tile = board.charCodeAt(cell) - A;
    distance += DISTANCES[16 * cell + tile];
    if (cell < 12 && (cell & 3) < 3) {
      if (tile === cell + 5 && board.charCodeAt(cell + 4) - A === cell + 1) distance += 2;
      if (tile === cell + 2 && board.charCodeAt(cell + 1) - A === cell + 1) distance += 2;
    }
  }
  return distance;
}

function puzzle(tiles) {
  return {
    start: pack(tiles),
    goal: pack([1, 2, 3, 4, 5, 6, 7, 8, 9, 10, 11, 12, 13, 14, 15, 0]),
    neighbours: puzzleNeighbours,
    heuristic: puzzleHeuristic,
    cost: () => 1,
  };
}

// The weights are the same as in densegraph.jl
function denseGraph([n, goal]) {
  const weights = Array.from({ length: n + 1 }, () => new Int32Array(n + 1));
  let x = 1;
  for (let i = 1; i <= n; i++) {
    for (let j = i + 1; j <= n; j++) {
      x = (x * 48271) % 2147483647;
      weights[i][j] = weights[j][i] = 1 + (x % 1000000);
    }
  }
  const nodes = Array.from({ length: n }, (_, i) => i + 1);
  return {
    start: 1,
    goal,
    neighbours: () => nodes,
    heuristic: () => 0,
    cost: (i, j) => weights[i][j],
  };
}

function squaresGraph([n]) {
  const nodes = Array.from({ length: n }, (_, i) => i + 1);
  return {
    start: 1,
    goal: n,
    neighbours: () => nodes,
    heuristic: () => 0,
    cost: (i, j) => (i - j) ** 2,
  };
}

const PROBLEMS = {
  collatz,
  '15puzzle': puzzle,
  densegraph: denseGraph,
  squaresgraph: squaresGraph,
};

function pathCost(path, cost) {
  let total = 0;
  for (let i = 1; i < path.length; i++) total += cost(path[i - 1], path[i]);
  return total;
}

const SOLVERS = {
  'a-star': (problem, timeout) => {
    let expanded = 0;
    const res = aStar({
      start: problem.start,
      isEnd: (state) => state === problem.goal,
      neighbor: (state) => {
        expanded++;
        return problem.neighbours(state);
      },
      distance: problem.cost,
      heuristic: problem.heuristic,
      timeout: 1000 * timeout,
    });
    return { status: res.status, cost: res.cost, expanded };
  },

  // ngraph.path works on graphs that are already in memory. This object has the only two methods
  // of a graph that it uses, and generates the nodes when they are visited.
  'ngraph.path': (problem, timeout) => {
    const deadline = performance.now() + 1000 * timeout;
    const goal = { id: problem.goal };
    let expanded = 0;
    const graph = {
      getNode: (id) => (id === problem.goal ? goal : { id }),
      forEachLinkedNode: (id, callback) => {
        if (performance.now() > deadline) throw new Timeout();
        expanded++;
        for (const state of problem.neighbours(id)) callback(graph.getNode(state));
      },
    };
    const finder = ngraphAStar(graph, {
      heuristic: (node) => problem.heuristic(node.id),
      distance: (to, from) => problem.cost(from.id, to.id),
    });
    try {
      const path = finder.find(problem.start, problem.goal).map((node) => node.id);
      const status = path.length > 0 ? 'success' : 'nopath';
      return { status, cost: pathCost(path.reverse(), problem.cost), expanded };
    } catch (error) {
      if (!(error instanceof Timeout)) throw error;
      return { status: 'timeout', cost: 0, expanded };
    }
  },
};

function median(values) {
  const sorted = [...values].sort((a, b) => a - b);
  const middle = sorted.length >> 1;
  return sorted.length % 2 === 1 ? sorted[middle] : (sorted[middle - 1] + sorted[middle]) / 2;
}

const [library, timeoutArg, kind, ...data] = process.argv.slice(2);
const solve = SOLVERS[library];
const timeout = Number(timeoutArg);
const problem = PROBLEMS[kind](data.map(Number));

// the first call is slower because the code isn't optimized yet
solve(problem, Math.min(timeout, 1));

const times = [];
let total = 0;
let res;
while (total < 2) {
  const start = performance.now();
  res = solve(problem, timeout);
  times.push((performance.now() - start) / 1000);
  total += times.at(-1);
}
const memory = 1024 * process.resourceUsage().maxRSS;
console.log(res.status, res.cost, res.expanded, median(times), memory);
