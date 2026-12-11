class AStarPlanner {
  constructor(grid) {
    this.grid = grid;
    this.rows = grid.length;
    this.cols = grid[0].length;
    this.cache = new Map();
  }

  invalidateCache() {
    this.cache.clear();
  }

  manhattan(a, b) {
    return Math.abs(a.r - b.r) + Math.abs(a.c - b.c);
  }

  inBounds(r, c) {
    return r >= 0 && r < this.rows && c >= 0 && c < this.cols;
  }

  isWalkable(r, c) {
    return this.inBounds(r, c) && this.grid[r][c] !== 1;
  }

  getNeighbors(r, c) {
    const dirs = [
      { dr: -1, dc: 0 },
      { dr: 1, dc: 0 },
      { dr: 0, dc: -1 },
      { dr: 0, dc: 1 },
    ];
    const result = [];
    for (const { dr, dc } of dirs) {
      const nr = r + dr;
      const nc = c + dc;
      if (this.isWalkable(nr, nc)) {
        result.push({ r: nr, c: nc });
      }
    }
    return result;
  }

  findPath(start, goal, useCache = false) {
    if (!start || !goal) {
      return { found: false, path: [], distance: Infinity, expandedCount: 0, expandedNodes: [] };
    }

    const key = `${start.r},${start.c}->${goal.r},${goal.c}`;
    if (useCache && this.cache.has(key)) {
      const cached = this.cache.get(key);
      return {
        ...cached,
        path: cached.path.map((p) => ({ ...p })),
        expandedNodes: cached.expandedNodes.map((p) => ({ ...p })),
      };
    }

    if (!this.isWalkable(start.r, start.c) || !this.isWalkable(goal.r, goal.c)) {
      return { found: false, path: [], distance: Infinity, expandedCount: 0, expandedNodes: [] };
    }

    if (start.r === goal.r && start.c === goal.c) {
      return {
        found: true,
        path: [{ r: start.r, c: start.c }],
        distance: 0,
        expandedCount: 0,
        expandedNodes: [],
      };
    }

    const totalCells = this.rows * this.cols;
    const idx = (r, c) => r * this.cols + c;

    const gScore = new Float64Array(totalCells).fill(Infinity);
    const fScore = new Float64Array(totalCells).fill(Infinity);
    const cameFrom = new Int32Array(totalCells).fill(-1);
    const closed = new Uint8Array(totalCells);
    const inOpen = new Uint8Array(totalCells);

    const openSet = [];
    const startIdx = idx(start.r, start.c);
    gScore[startIdx] = 0;
    fScore[startIdx] = this.manhattan(start, goal);
    openSet.push({ r: start.r, c: start.c, i: startIdx });
    inOpen[startIdx] = 1;

    const expandedNodes = [];

    while (openSet.length > 0) {
      openSet.sort((a, b) => {
        if (fScore[a.i] !== fScore[b.i]) return fScore[a.i] - fScore[b.i];
        return this.manhattan(a, goal) - this.manhattan(b, goal);
      });

      const current = openSet.shift();
      inOpen[current.i] = 0;

      if (current.r === goal.r && current.c === goal.c) {
        const path = [];
        let currIdx = current.i;
        while (currIdx !== -1) {
          const pr = Math.floor(currIdx / this.cols);
          const pc = currIdx % this.cols;
          path.push({ r: pr, c: pc });
          currIdx = cameFrom[currIdx];
        }
        path.reverse();

        const res = {
          found: true,
          path,
          distance: path.length - 1,
          expandedCount: expandedNodes.length,
          expandedNodes,
        };

        if (useCache) {
          this.cache.set(key, {
            ...res,
            path: res.path.map((p) => ({ ...p })),
            expandedNodes: res.expandedNodes.map((p) => ({ ...p })),
          });
        }
        return res;
      }

      closed[current.i] = 1;
      expandedNodes.push({ r: current.r, c: current.c });

      for (const nb of this.getNeighbors(current.r, current.c)) {
        const nIdx = idx(nb.r, nb.c);
        if (closed[nIdx]) continue;

        const tentativeG = gScore[current.i] + 1;
        if (tentativeG < gScore[nIdx]) {
          cameFrom[nIdx] = current.i;
          gScore[nIdx] = tentativeG;
          fScore[nIdx] = tentativeG + this.manhattan(nb, goal);

          if (!inOpen[nIdx]) {
            openSet.push({ r: nb.r, c: nb.c, i: nIdx });
            inOpen[nIdx] = 1;
          }
        }
      }
    }

    return {
      found: false,
      path: [],
      distance: Infinity,
      expandedCount: expandedNodes.length,
      expandedNodes,
    };
  }
}