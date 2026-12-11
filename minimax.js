class CompetitiveMinimax {
  constructor(astar) {
    this.astar = astar;
    this.nodesExpanded = 0;
  }

  getDistance(fromPos, toPos) {
    const res = this.astar.findPath(fromPos, toPos, true);
    return res.found ? res.distance : 9999;
  }

  evaluateState(r1Pos, r2Pos, r1Count, r2Count, remainingOrders) {
    let score = (r1Count - r2Count) * 100;

    for (const ord of remainingOrders) {
      const d1 = this.getDistance(r1Pos, ord);
      const d2 = this.getDistance(r2Pos, ord);
      if (d1 < d2) {
        score += Math.max(2, 25 - d1);
      } else if (d2 < d1) {
        score -= Math.max(2, 25 - d2);
      }
    }

    return score;
  }

  chooseNextOrder(r1Pos, r2Pos, r1Count, r2Count, remainingOrders, currentRobot = 1, maxDepth = 3) {
    this.nodesExpanded = 0;

    if (!remainingOrders || remainingOrders.length === 0) {
      return { order: null, orderIndex: -1, score: 0, expandedCount: 0 };
    }

    const isMaxTurn = currentRobot === 1;
    let bestOrderIdx = 0;
    let bestValue = isMaxTurn ? -Infinity : Infinity;
    let alpha = -Infinity;
    let beta = Infinity;

    for (let i = 0; i < remainingOrders.length; i++) {
      const chosen = remainingOrders[i];
      const nextRemaining = remainingOrders.filter((_, idx) => idx !== i);

      const nextR1Pos = currentRobot === 1 ? { r: chosen.r, c: chosen.c } : r1Pos;
      const nextR2Pos = currentRobot === 2 ? { r: chosen.r, c: chosen.c } : r2Pos;
      const nextR1Count = currentRobot === 1 ? r1Count + 1 : r1Count;
      const nextR2Count = currentRobot === 2 ? r2Count + 1 : r2Count;

      const travelDist =
        currentRobot === 1 ? this.getDistance(r1Pos, chosen) : this.getDistance(r2Pos, chosen);
      const travelBias = currentRobot === 1 ? -travelDist * 0.35 : travelDist * 0.35;

      const val =
        travelBias +
        this.minimax(
          nextR1Pos,
          nextR2Pos,
          nextR1Count,
          nextR2Count,
          nextRemaining,
          currentRobot === 1 ? 2 : 1,
          maxDepth - 1,
          alpha,
          beta
        );

      if (isMaxTurn) {
        if (val > bestValue) {
          bestValue = val;
          bestOrderIdx = i;
        }
        alpha = Math.max(alpha, bestValue);
      } else {
        if (val < bestValue) {
          bestValue = val;
          bestOrderIdx = i;
        }
        beta = Math.min(beta, bestValue);
      }

      if (beta <= alpha) break;
    }

    return {
      order: remainingOrders[bestOrderIdx],
      orderIndex: bestOrderIdx,
      score: bestValue,
      expandedCount: this.nodesExpanded,
    };
  }

  minimax(r1Pos, r2Pos, r1Count, r2Count, remainingOrders, turnRobot, depth, alpha, beta) {
    this.nodesExpanded++;

    if (depth <= 0 || remainingOrders.length === 0) {
      return this.evaluateState(r1Pos, r2Pos, r1Count, r2Count, remainingOrders);
    }

    const isMax = turnRobot === 1;

    if (isMax) {
      let maxEval = -Infinity;
      for (let i = 0; i < remainingOrders.length; i++) {
        const ord = remainingOrders[i];
        const nextRem = remainingOrders.filter((_, idx) => idx !== i);
        const ev = this.minimax(
          { r: ord.r, c: ord.c },
          r2Pos,
          r1Count + 1,
          r2Count,
          nextRem,
          2,
          depth - 1,
          alpha,
          beta
        );
        maxEval = Math.max(maxEval, ev);
        alpha = Math.max(alpha, maxEval);
        if (beta <= alpha) break;
      }
      return maxEval;
    } else {
      let minEval = Infinity;
      for (let i = 0; i < remainingOrders.length; i++) {
        const ord = remainingOrders[i];
        const nextRem = remainingOrders.filter((_, idx) => idx !== i);
        const ev = this.minimax(
          r1Pos,
          { r: ord.r, c: ord.c },
          r1Count,
          r2Count + 1,
          nextRem,
          1,
          depth - 1,
          alpha,
          beta
        );
        minEval = Math.min(minEval, ev);
        beta = Math.min(beta, minEval);
        if (beta <= alpha) break;
      }
      return minEval;
    }
  }
}