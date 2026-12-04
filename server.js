/**
 * Node.js High-Performance Localhost Web Server for Intelligent Maze Robot.
 * Serves the 3D WebGL / Three.js simulation and provides real-time REST APIs
 * for maze generation (guaranteeing 1-2 paths), BFS/DFS/A* pathfinding,
 * benchmark comparisons, and CSV export.
 */

const http = require('http');
const fs = require('fs');
const path = require('path');
const url = require('url');

const PORT = 5000;
const RESULTS_DIR = path.join(__dirname, 'results');
if (!fs.existsSync(RESULTS_DIR)) {
  fs.mkdirSync(RESULTS_DIR, { recursive: true });
}

// 4-Directional orthogonal movements (dx, dy)
const DIRECTIONS = [
  [0, -1], // North
  [1, 0],  // East
  [0, 1],  // South
  [-1, 0]  // West
];

// Difficulty presets
const PRESETS = {
  'Easy': { width: 11, height: 11 },
  'Medium': { width: 19, height: 19 },
  'Hard': { width: 27, height: 27 },
  'Expert': { width: 35, height: 35 }
};

// ==========================================
// MAZE GENERATION (WITH 1 TO 2 PATHS)
// ==========================================
function generateMaze(difficulty = 'Medium') {
  const preset = PRESETS[difficulty] || PRESETS['Medium'];
  const w = preset.width;
  const h = preset.height;

  // Initialize solid walls (1)
  const grid = Array.from({ length: h }, () => Array(w).fill(1));
  const start = [1, 1];
  const goal = [w - 2, h - 2];

  // Depth-First Carving
  const stack = [start];
  grid[start[1]][start[0]] = 0;
  const visited = new Set([`${start[0]},${start[1]}`]);

  while (stack.length > 0) {
    const [cx, cy] = stack[stack.length - 1];
    const neighbors = [];

    for (const [dx, dy] of DIRECTIONS) {
      const nx = cx + dx * 2;
      const ny = cy + dy * 2;
      if (nx >= 1 && nx < w - 1 && ny >= 1 && ny < h - 1) {
        if (!visited.has(`${nx},${ny}`)) {
          neighbors.push([nx, ny, cx + dx, cy + dy]);
        }
      }
    }

    if (neighbors.length > 0) {
      const chosen = neighbors[Math.floor(Math.random() * neighbors.length)];
      const [nx, ny, wx, wy] = chosen;
      grid[wy][wx] = 0;
      grid[ny][nx] = 0;
      visited.add(`${nx},${ny}`);
      stack.push([nx, ny]);
    } else {
      stack.pop();
    }
  }

  // Ensure goal is open
  grid[goal[1]][goal[0]] = 0;

  // Ensure 1 to 2 paths from start to goal
  ensureOneToTwoPaths(grid, w, h, start, goal);

  let walkable = 0;
  let walls = 0;
  for (let y = 0; y < h; y++) {
    for (let x = 0; x < w; x++) {
      if (grid[y][x] === 0) walkable++;
      else walls++;
    }
  }

  return {
    width: w,
    height: h,
    difficulty,
    grid,
    start,
    goal,
    total_cells: w * h,
    walkable_cells: walkable,
    wall_cells: walls
  };
}

function countPaths(grid, w, h, start, goal, limit = 3) {
  let count = 0;
  const visited = new Set([`${start[0]},${start[1]}`]);

  function dfs(cx, cy) {
    if (count >= limit) return;
    if (cx === goal[0] && cy === goal[1]) {
      count++;
      return;
    }
    for (const [dx, dy] of DIRECTIONS) {
      const nx = cx + dx;
      const ny = cy + dy;
      if (nx >= 0 && nx < w && ny >= 0 && ny < h && grid[ny][nx] === 0) {
        const key = `${nx},${ny}`;
        if (!visited.has(key)) {
          visited.add(key);
          dfs(nx, ny);
          visited.delete(key);
        }
      }
    }
  }

  dfs(start[0], start[1]);
  return count;
}

function ensureOneToTwoPaths(grid, w, h, start, goal) {
  const initial = countPaths(grid, w, h, start, goal, 3);
  if (initial >= 2) return;

  const candidates = [];
  for (let y = 1; y < h - 1; y++) {
    for (let x = 1; x < w - 1; x++) {
      if (grid[y][x] === 1) {
        for (const [dx, dy] of [[1, 0], [0, 1]]) {
          const c1x = x - dx, c1y = y - dy;
          const c2x = x + dx, c2y = y + dy;
          if (c1x >= 0 && c1x < w && c1y >= 0 && c1y < h && c2x >= 0 && c2x < w && c2y >= 0 && c2y < h) {
            if (grid[c1y][c1x] === 0 && grid[c2y][c2x] === 0) {
              grid[y][x] = 0;
              const c = countPaths(grid, w, h, start, goal, 3);
              grid[y][x] = 1;
              if (c === 2) {
                candidates.push([x, y]);
                break;
              }
            }
          }
        }
      }
    }
  }

  if (candidates.length > 0) {
    const chosen = candidates[Math.floor(Math.random() * candidates.length)];
    grid[chosen[1]][chosen[0]] = 0;
  }
}

// ==========================================
// SEARCH ALGORITHMS (BFS, DFS, A*)
// ==========================================
function reconstructPath(parent, start, goal) {
  const path = [];
  let curr = `${goal[0]},${goal[1]}`;
  const startKey = `${start[0]},${start[1]}`;

  while (curr) {
    const [x, y] = curr.split(',').map(Number);
    path.push([x, y]);
    if (curr === startKey) break;
    curr = parent[curr];
  }
  path.reverse();
  return (path.length > 0 && path[0][0] === start[0] && path[0][1] === start[1]) ? path : [];
}

// 1. BFS
function solveBFS(grid, start, goal) {
  const t0 = performance.now();
  const h = grid.length;
  const w = grid[0].length;
  const queue = [start];
  const visited = new Set([`${start[0]},${start[1]}`]);
  const visitedOrder = [];
  const parent = {};
  parent[`${start[0]},${start[1]}`] = null;
  let found = false;

  while (queue.length > 0) {
    const curr = queue.shift();
    visitedOrder.push(curr);

    if (curr[0] === goal[0] && curr[1] === goal[1]) {
      found = true;
      break;
    }

    for (const [dx, dy] of DIRECTIONS) {
      const nx = curr[0] + dx;
      const ny = curr[1] + dy;
      const key = `${nx},${ny}`;
      if (nx >= 0 && nx < w && ny >= 0 && ny < h && grid[ny][nx] === 0) {
        if (!visited.has(key)) {
          visited.add(key);
          parent[key] = `${curr[0]},${curr[1]}`;
          queue.push([nx, ny]);
        }
      }
    }
  }

  const elapsed = performance.now() - t0;
  const finalPath = found ? reconstructPath(parent, start, goal) : [];

  return {
    algorithm: 'BFS',
    success: found,
    path: finalPath,
    visited_order: visitedOrder,
    execution_time_ms: Math.round(elapsed * 1000) / 1000,
    visited_nodes_count: visitedOrder.length,
    path_length: finalPath.length,
    path_cost: Math.max(0, finalPath.length - 1)
  };
}

// 2. DFS
function solveDFS(grid, start, goal) {
  const t0 = performance.now();
  const h = grid.length;
  const w = grid[0].length;
  const stack = [start];
  const visited = new Set([`${start[0]},${start[1]}`]);
  const visitedOrder = [];
  const parent = {};
  parent[`${start[0]},${start[1]}`] = null;
  let found = false;

  while (stack.length > 0) {
    const curr = stack.pop();
    visitedOrder.push(curr);

    if (curr[0] === goal[0] && curr[1] === goal[1]) {
      found = true;
      break;
    }

    // Reverse order for intuitive traversal
    for (let i = DIRECTIONS.length - 1; i >= 0; i--) {
      const [dx, dy] = DIRECTIONS[i];
      const nx = curr[0] + dx;
      const ny = curr[1] + dy;
      const key = `${nx},${ny}`;
      if (nx >= 0 && nx < w && ny >= 0 && ny < h && grid[ny][nx] === 0) {
        if (!visited.has(key)) {
          visited.add(key);
          parent[key] = `${curr[0]},${curr[1]}`;
          stack.push([nx, ny]);
        }
      }
    }
  }

  const elapsed = performance.now() - t0;
  const finalPath = found ? reconstructPath(parent, start, goal) : [];

  return {
    algorithm: 'DFS',
    success: found,
    path: finalPath,
    visited_order: visitedOrder,
    execution_time_ms: Math.round(elapsed * 1000) / 1000,
    visited_nodes_count: visitedOrder.length,
    path_length: finalPath.length,
    path_cost: Math.max(0, finalPath.length - 1)
  };
}

// 3. A* Search
function solveAStar(grid, start, goal) {
  const t0 = performance.now();
  const h = grid.length;
  const w = grid[0].length;

  const manhattan = (p1, p2) => Math.abs(p1[0] - p2[0]) + Math.abs(p1[1] - p2[1]);

  // Priority queue elements: { node: [x,y], f, g }
  const openSet = [{ node: start, f: manhattan(start, goal), g: 0 }];
  const gScore = {};
  gScore[`${start[0]},${start[1]}`] = 0;
  const parent = {};
  parent[`${start[0]},${start[1]}`] = null;

  const visitedOrder = [];
  const closedSet = new Set();
  let found = false;

  while (openSet.length > 0) {
    // Pop lowest f
    openSet.sort((a, b) => a.f - b.f);
    const { node: curr, g: currG } = openSet.shift();
    const currKey = `${curr[0]},${curr[1]}`;

    if (closedSet.has(currKey)) continue;
    closedSet.add(currKey);
    visitedOrder.push(curr);

    if (curr[0] === goal[0] && curr[1] === goal[1]) {
      found = true;
      break;
    }

    for (const [dx, dy] of DIRECTIONS) {
      const nx = curr[0] + dx;
      const ny = curr[1] + dy;
      const nKey = `${nx},${ny}`;

      if (nx >= 0 && nx < w && ny >= 0 && ny < h && grid[ny][nx] === 0) {
        const tentativeG = currG + 1.0;
        if (!(nKey in gScore) || tentativeG < gScore[nKey]) {
          gScore[nKey] = tentativeG;
          const f = tentativeG + manhattan([nx, ny], goal);
          parent[nKey] = currKey;
          openSet.push({ node: [nx, ny], f, g: tentativeG });
        }
      }
    }
  }

  const elapsed = performance.now() - t0;
  const finalPath = found ? reconstructPath(parent, start, goal) : [];

  return {
    algorithm: 'A*',
    success: found,
    path: finalPath,
    visited_order: visitedOrder,
    execution_time_ms: Math.round(elapsed * 1000) / 1000,
    visited_nodes_count: visitedOrder.length,
    path_length: finalPath.length,
    path_cost: Math.max(0, finalPath.length - 1)
  };
}

// ==========================================
// BENCHMARK COMPARISON & CSV EXPORT
// ==========================================
let lastComparisonResults = [];

function runBenchmark(grid, start, goal) {
  const bfs = solveBFS(grid, start, goal);
  const dfs = solveDFS(grid, start, goal);
  const astar = solveAStar(grid, start, goal);

  const results = [
    {
      algorithm: 'BFS',
      execution_time_ms: bfs.execution_time_ms,
      visited_nodes: bfs.visited_nodes_count,
      path_length: bfs.path_length,
      path_cost: bfs.path_cost,
      success: bfs.success,
      status: bfs.success ? 'Success' : 'Failure'
    },
    {
      algorithm: 'DFS',
      execution_time_ms: dfs.execution_time_ms,
      visited_nodes: dfs.visited_nodes_count,
      path_length: dfs.path_length,
      path_cost: dfs.path_cost,
      success: dfs.success,
      status: dfs.success ? 'Success' : 'Failure'
    },
    {
      algorithm: 'A*',
      execution_time_ms: astar.execution_time_ms,
      visited_nodes: astar.visited_nodes_count,
      path_length: astar.path_length,
      path_cost: astar.path_cost,
      success: astar.success,
      status: astar.success ? 'Success' : 'Failure'
    }
  ];

  lastComparisonResults = results;

  // Export CSV
  const csvContent = [
    'algorithm,execution_time_ms,visited_nodes,path_length,path_cost,success,status',
    ...results.map(r => `${r.algorithm},${r.execution_time_ms},${r.visited_nodes},${r.path_length},${r.path_cost},${r.success},${r.status}`)
  ].join('\n');
  fs.writeFileSync(path.join(RESULTS_DIR, 'algorithm_comparison.csv'), csvContent);

  return results;
}

// Generate an SVG comparison chart for the modal
function generateSVGChart(results) {
  if (!results || results.length === 0) results = lastComparisonResults;
  if (!results || results.length === 0) return '<svg width="700" height="220"></svg>';

  const maxTime = Math.max(...results.map(r => r.execution_time_ms), 0.1);
  const maxNodes = Math.max(...results.map(r => r.visited_nodes), 1);
  const maxLen = Math.max(...results.map(r => r.path_length), 1);

  const colors = ['#3b82f6', '#f97316', '#00d9ff'];

  let svg = `<svg xmlns="http://www.w3.org/2000/svg" width="760" height="220" viewBox="0 0 760 220" style="background:#0a0f1a; font-family:'JetBrains Mono',monospace;">
    <text x="380" y="22" fill="#00d9ff" font-size="13" font-weight="bold" text-anchor="middle">Algorithm Performance Comparison (BFS vs DFS vs A*)</text>
    
    <!-- Panel 1: Execution Time -->
    <rect x="20" y="35" width="225" height="175" fill="#121a29" stroke="#1f3654" rx="4"/>
    <text x="132" y="52" fill="#94a6bf" font-size="11" font-weight="bold" text-anchor="middle">Execution Time (ms)</text>
    
    <!-- Panel 2: Visited Nodes -->
    <rect x="265" y="35" width="225" height="175" fill="#121a29" stroke="#1f3654" rx="4"/>
    <text x="377" y="52" fill="#94a6bf" font-size="11" font-weight="bold" text-anchor="middle">Visited Nodes (Explored)</text>
    
    <!-- Panel 3: Path Length -->
    <rect x="510" y="35" width="225" height="175" fill="#121a29" stroke="#1f3654" rx="4"/>
    <text x="622" y="52" fill="#94a6bf" font-size="11" font-weight="bold" text-anchor="middle">Final Path Length (Steps)</text>
  `;

  results.forEach((r, i) => {
    const xBase1 = 45 + i * 65;
    const h1 = Math.max(6, (r.execution_time_ms / maxTime) * 110);
    const y1 = 180 - h1;
    svg += `<rect x="${xBase1}" y="${y1}" width="42" height="${h1}" fill="${colors[i]}" rx="2"/>
            <text x="${xBase1 + 21}" y="${y1 - 5}" fill="#f0f5fa" font-size="9.5" font-weight="bold" text-anchor="middle">${r.execution_time_ms}ms</text>
            <text x="${xBase1 + 21}" y="196" fill="#94a6bf" font-size="10" font-weight="bold" text-anchor="middle">${r.algorithm}</text>`;

    const xBase2 = 290 + i * 65;
    const h2 = Math.max(6, (r.visited_nodes / maxNodes) * 110);
    const y2 = 180 - h2;
    svg += `<rect x="${xBase2}" y="${y2}" width="42" height="${h2}" fill="${colors[i]}" rx="2"/>
            <text x="${xBase2 + 21}" y="${y2 - 5}" fill="#f0f5fa" font-size="9.5" font-weight="bold" text-anchor="middle">${r.visited_nodes}</text>
            <text x="${xBase2 + 21}" y="196" fill="#94a6bf" font-size="10" font-weight="bold" text-anchor="middle">${r.algorithm}</text>`;

    const xBase3 = 535 + i * 65;
    const h3 = Math.max(6, (r.path_length / maxLen) * 110);
    const y3 = 180 - h3;
    svg += `<rect x="${xBase3}" y="${y3}" width="42" height="${h3}" fill="${colors[i]}" rx="2"/>
            <text x="${xBase3 + 21}" y="${y3 - 5}" fill="#f0f5fa" font-size="9.5" font-weight="bold" text-anchor="middle">${r.path_length}</text>
            <text x="${xBase3 + 21}" y="196" fill="#94a6bf" font-size="10" font-weight="bold" text-anchor="middle">${r.algorithm}</text>`;
  });

  svg += '</svg>';
  return svg;
}

// ==========================================
// HTTP SERVER ROUTING
// ==========================================
const server = http.createServer((req, res) => {
  const parsed = url.parse(req.url, true);
  const pathname = parsed.pathname;

  // CORS headers
  res.setHeader('Access-Control-Allow-Origin', '*');
  res.setHeader('Access-Control-Allow-Methods', 'GET, POST, OPTIONS');
  res.setHeader('Access-Control-Allow-Headers', 'Content-Type');

  if (req.method === 'OPTIONS') {
    res.writeHead(204);
    res.end();
    return;
  }

  if (req.method === 'GET') {
    if (pathname === '/' || pathname === '/index.html') {
      const htmlPath = path.join(__dirname, 'web', 'index.html');
      fs.readFile(htmlPath, 'utf8', (err, data) => {
        if (err) {
          res.writeHead(500, { 'Content-Type': 'text/plain' });
          res.end('Error loading index.html');
          return;
        }
        res.writeHead(200, { 'Content-Type': 'text/html; charset=utf-8' });
        res.end(data);
      });
    } else if (pathname === '/api/csv') {
      const csvPath = path.join(RESULTS_DIR, 'algorithm_comparison.csv');
      if (fs.existsSync(csvPath)) {
        res.writeHead(200, {
          'Content-Type': 'text/csv; charset=utf-8',
          'Content-Disposition': 'attachment; filename="algorithm_comparison.csv"'
        });
        fs.createReadStream(csvPath).pipe(res);
      } else {
        res.writeHead(404, { 'Content-Type': 'text/plain' });
        res.end('CSV not generated yet.');
      }
    } else if (pathname === '/api/chart') {
      // Return dynamic SVG chart
      const svg = generateSVGChart();
      res.writeHead(200, { 'Content-Type': 'image/svg+xml' });
      res.end(svg);
    } else {
      res.writeHead(404, { 'Content-Type': 'text/plain' });
      res.end('Not Found');
    }
  } else if (req.method === 'POST') {
    let body = '';
    req.on('data', chunk => { body += chunk; });
    req.on('end', () => {
      let payload = {};
      try {
        if (body) payload = JSON.parse(body);
      } catch (e) {
        res.writeHead(400, { 'Content-Type': 'application/json' });
        res.end(JSON.stringify({ error: 'Invalid JSON' }));
        return;
      }

      if (pathname === '/api/generate') {
        const maze = generateMaze(payload.difficulty || 'Medium');
        res.writeHead(200, { 'Content-Type': 'application/json' });
        res.end(JSON.stringify(maze));
      } else if (pathname === '/api/solve') {
        const { grid, start, goal, algorithm } = payload;
        if (!grid || !start || !goal) {
          res.writeHead(400, { 'Content-Type': 'application/json' });
          res.end(JSON.stringify({ error: 'Missing parameters' }));
          return;
        }
        let sol;
        if (algorithm === 'BFS') sol = solveBFS(grid, start, goal);
        else if (algorithm === 'DFS') sol = solveDFS(grid, start, goal);
        else sol = solveAStar(grid, start, goal);

        res.writeHead(200, { 'Content-Type': 'application/json' });
        res.end(JSON.stringify(sol));
      } else if (pathname === '/api/compare') {
        const { grid, start, goal } = payload;
        const results = runBenchmark(grid, start, goal);
        res.writeHead(200, { 'Content-Type': 'application/json' });
        res.end(JSON.stringify({
          results,
          chart_url: '/api/chart',
          csv_url: '/api/csv'
        }));
      } else {
        res.writeHead(404, { 'Content-Type': 'application/json' });
        res.end(JSON.stringify({ error: 'Endpoint not found' }));
      }
    });
  }
});

server.listen(PORT, '127.0.0.1', () => {
  console.log(`================================================================`);
  console.log(` Intelligent Maze-Solving Robot - Web Server Online`);
  console.log(` Local URL: http://localhost:${PORT} (or http://127.0.0.1:${PORT})`);
  console.log(`================================================================`);
});
