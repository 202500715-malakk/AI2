class OrderOptimizer {
  constructor(astar) {
    this.astar = astar;
  }

  evaluateSequence(startPos, orders, stationPos, perm) {
    if (!orders || orders.length === 0) {
      const back = this.astar.findPath(startPos, stationPos, true);
      return {
        valid: back.found,
        distance: back.found ? back.distance : Infinity,
        expandedCount: back.expandedCount,
        segments: back.found ? [back] : [],
      };
    }

    let current = startPos;
    let totalDist = 0;
    let totalExpanded = 0;
    const segments = [];

    for (const orderIdx of perm) {
      const target = orders[orderIdx];
      if (!target) {
        return { valid: false, distance: Infinity, expandedCount: totalExpanded, segments: [] };
      }
      const seg = this.astar.findPath(current, target, true);
      if (!seg.found) {
        return {
          valid: false,
          distance: Infinity,
          expandedCount: totalExpanded + seg.expandedCount,
          segments: [],
        };
      }
      totalDist += seg.distance;
      totalExpanded += seg.expandedCount;
      segments.push(seg);
      current = target;
    }

    const returnSeg = this.astar.findPath(current, stationPos, true);
    if (!returnSeg.found) {
      return {
        valid: false,
        distance: Infinity,
        expandedCount: totalExpanded + returnSeg.expandedCount,
        segments: [],
      };
    }

    totalDist += returnSeg.distance;
    totalExpanded += returnSeg.expandedCount;
    segments.push(returnSeg);

    return {
      valid: true,
      distance: totalDist,
      expandedCount: totalExpanded,
      segments,
    };
  }

  getListedOrder(startPos, orders, stationPos) {
    const perm = orders.map((_, i) => i);
    const evalRes = this.evaluateSequence(startPos, orders, stationPos, perm);
    return {
      sequence: perm,
      ...evalRes,
    };
  }

  hillClimb(startPos, orders, stationPos, restarts = 12, maxStepsPerRestart = 120) {
    const n = orders.length;
    if (n <= 1) {
      const perm = n === 1 ? [0] : [];
      return { sequence: perm, ...this.evaluateSequence(startPos, orders, stationPos, perm) };
    }

    let bestGlobalPerm = null;
    let bestGlobalEval = null;

    for (let r = 0; r < restarts; r++) {
      let currentPerm = orders.map((_, i) => i);
      if (r > 0) {
        for (let i = currentPerm.length - 1; i > 0; i--) {
          const j = Math.floor(Math.random() * (i + 1));
          [currentPerm[i], currentPerm[j]] = [currentPerm[j], currentPerm[i]];
        }
      }

      let currentEval = this.evaluateSequence(startPos, orders, stationPos, currentPerm);

      let steps = 0;
      while (steps < maxStepsPerRestart) {
        steps++;
        let bestNeighborPerm = null;
        let bestNeighborDist = currentEval.valid ? currentEval.distance : Infinity;
        let bestNeighborEval = null;

        for (let i = 0; i < n - 1; i++) {
          for (let j = i + 1; j < n; j++) {
            const candidate = currentPerm.slice();
            [candidate[i], candidate[j]] = [candidate[j], candidate[i]];
            const candEval = this.evaluateSequence(startPos, orders, stationPos, candidate);

            if (candEval.valid && candEval.distance < bestNeighborDist) {
              bestNeighborDist = candEval.distance;
              bestNeighborPerm = candidate;
              bestNeighborEval = candEval;
            }
          }
        }

        if (bestNeighborPerm) {
          currentPerm = bestNeighborPerm;
          currentEval = bestNeighborEval;
        } else {
          break;
        }
      }

      if (
        currentEval.valid &&
        (!bestGlobalEval || !bestGlobalEval.valid || currentEval.distance < bestGlobalEval.distance)
      ) {
        bestGlobalPerm = currentPerm.slice();
        bestGlobalEval = currentEval;
      }
    }

    if (!bestGlobalEval || !bestGlobalEval.valid) {
      const fallback = orders.map((_, i) => i);
      return {
        sequence: fallback,
        ...this.evaluateSequence(startPos, orders, stationPos, fallback),
      };
    }

    const exactBest = this.evaluateSequence(startPos, orders, stationPos, bestGlobalPerm);
    return {
      sequence: bestGlobalPerm,
      ...exactBest,
    };
  }

  geneticAlgorithm(
    startPos,
    orders,
    stationPos,
    { popSize = 36, generations = 55, mutationRate = 0.25 } = {}
  ) {
    const n = orders.length;
    if (n <= 1) {
      const perm = n === 1 ? [0] : [];
      return { sequence: perm, ...this.evaluateSequence(startPos, orders, stationPos, perm) };
    }

    const randomPerm = () => {
      const arr = orders.map((_, i) => i);
      for (let i = arr.length - 1; i > 0; i--) {
        const j = Math.floor(Math.random() * (i + 1));
        [arr[i], arr[j]] = [arr[j], arr[i]];
      }
      return arr;
    };

    const orderCrossover = (parentA, parentB) => {
      const start = Math.floor(Math.random() * n);
      const end = start + Math.floor(Math.random() * (n - start));
      const child = new Array(n).fill(-1);
      const used = new Set();

      for (let i = start; i <= end; i++) {
        child[i] = parentA[i];
        used.add(parentA[i]);
      }

      let cursor = 0;
      for (let i = 0; i < n; i++) {
        if (child[i] === -1) {
          while (used.has(parentB[cursor])) cursor++;
          child[i] = parentB[cursor++];
        }
      }
      return child;
    };

    const mutateSwap = (perm) => {
      const copy = perm.slice();
      const i = Math.floor(Math.random() * n);
      let j = Math.floor(Math.random() * n);
      if (n > 1) {
        while (j === i) j = Math.floor(Math.random() * n);
        [copy[i], copy[j]] = [copy[j], copy[i]];
      }
      return copy;
    };

    const scorePerm = (perm) => {
      const ev = this.evaluateSequence(startPos, orders, stationPos, perm);
      const fitness = ev.valid && ev.distance > 0 ? 10000 / ev.distance : 0.0001;
      return { perm, ev, fitness };
    };

    let population = [];
    population.push(scorePerm(orders.map((_, i) => i)));
    while (population.length < popSize) {
      population.push(scorePerm(randomPerm()));
    }

    let bestOverall = population.reduce((acc, item) =>
      item.ev.valid && (!acc.ev.valid || item.ev.distance < acc.ev.distance) ? item : acc
    );

    const tournamentSelect = () => {
      const k = 3;
      let best = population[Math.floor(Math.random() * population.length)];
      for (let i = 1; i < k; i++) {
        const challenger = population[Math.floor(Math.random() * population.length)];
        if (challenger.fitness > best.fitness) best = challenger;
      }
      return best.perm;
    };

    for (let g = 0; g < generations; g++) {
      population.sort((a, b) => b.fitness - a.fitness);
      const nextGen = [population[0]];

      while (nextGen.length < popSize) {
        const p1 = tournamentSelect();
        const p2 = tournamentSelect();
        let childPerm = orderCrossover(p1, p2);
        if (Math.random() < mutationRate) {
          childPerm = mutateSwap(childPerm);
        }
        const scoredChild = scorePerm(childPerm);
        nextGen.push(scoredChild);

        if (
          scoredChild.ev.valid &&
          (!bestOverall.ev.valid || scoredChild.ev.distance < bestOverall.ev.distance)
        ) {
          bestOverall = scoredChild;
        }
      }
      population = nextGen;
    }

    const exactBest = this.evaluateSequence(startPos, orders, stationPos, bestOverall.perm);
    return {
      sequence: bestOverall.perm,
      ...exactBest,
    };
  }
}