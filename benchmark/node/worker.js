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

// Moves needed along a row or a column with these 4 tiles: the distance of each tile from its
// goal position in that direction, plus 2 for each tile that has to leave the line to let the
// others pass. `goalOf(tile)` returns the goal line of a tile and its goal position in that line.
function lineCost(goalOf, line, tiles) {
  let distance = 0;
  let longest = 0;
  const goals = []; // goal positions of the tiles that are already in their goal line
  const ordered = []; // for each one of them, how many can stay up to there, itself included
  tiles.forEach((tile, i) => {
    if (tile === 0) return;
    const [goalLine, goal] = goalOf(tile);
    distance += Math.abs(i - goal);
    if (goalLine === line) {
      const stay = 1 + Math.max(0, ...ordered.filter((_, j) => goals[j] < goal));
      goals.push(goal);
      ordered.push(stay);
      longest = Math.max(longest, stay);
    }
  });
  return distance + 2 * (goals.length - longest);
}

// A line has only 2^16 possible values: compute all the costs once, by line << 16 | tiles
function lineCosts(goalOf) {
  const costs = new Uint8Array(4 << 16);
  for (let line = 0; line < 4; line++) {
    for (let tiles = 0; tiles < 1 << 16; tiles++) {
      const cells = [tiles & 15, (tiles >> 4) & 15, (tiles >> 8) & 15, tiles >> 12];
      costs[(line << 16) | tiles] = lineCost(goalOf, line, cells);
    }
  }
  return costs;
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

// Manhattan distance, plus 2 for each tile that has to leave its goal row or column to let
// others pass (linear conflict)
function makePuzzleHeuristic() {
  const rowCosts = lineCosts((tile) => [(tile - 1) >> 2, (tile - 1) & 3]);
  const columnCosts = lineCosts((tile) => [(tile - 1) & 3, (tile - 1) >> 2]);
  return (board) => {
    const tile = (cell) => board.charCodeAt(cell) - A;
    let distance = 0;
    for (let line = 0; line < 4; line++) {
      const row = 4 * line;
      distance +=
        rowCosts[
          (line << 16) | tile(row) | (tile(row + 1) << 4) | (tile(row + 2) << 8) | (tile(row + 3) << 12)
        ] +
        columnCosts[
          (line << 16) | tile(line) | (tile(line + 4) << 4) | (tile(line + 8) << 8) | (tile(line + 12) << 12)
        ];
    }
    return distance;
  };
}

function puzzle(tiles) {
  return {
    start: pack(tiles),
    goal: pack([1, 2, 3, 4, 5, 6, 7, 8, 9, 10, 11, 12, 13, 14, 15, 0]),
    neighbours: puzzleNeighbours,
    heuristic: makePuzzleHeuristic(),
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
