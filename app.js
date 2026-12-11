(() => {
  const ROWS = 18;
  const COLS = 18;
  const CELL_SIZE = 36;

  const canvas = document.getElementById("warehouseCanvas");
  const ctx = canvas.getContext("2d");
  const coordReadout = document.getElementById("coordReadout");

  const startBtn = document.getElementById("startBtn");
  const stepBtn = document.getElementById("stepBtn");
  const resetBtn = document.getElementById("resetBtn");
  const presetBtn = document.getElementById("presetBtn");
  const clearOrdersBtn = document.getElementById("clearOrdersBtn");

  const modeSelect = document.getElementById("modeSelect");
  const orderAlgoSelect = document.getElementById("orderAlgoSelect");
  const depthSelect = document.getElementById("depthSelect");
  const singleAlgoGroup = document.getElementById("singleAlgoGroup");
  const minimaxGroup = document.getElementById("minimaxGroup");

  const speedRange = document.getElementById("speedRange");
  const speedValue = document.getElementById("speedValue");
  const showExpandedCheck = document.getElementById("showExpandedCheck");

  const totalDistanceVal = document.getElementById("totalDistanceVal");
  const expandedNodesVal = document.getElementById("expandedNodesVal");
  const ordersCollectedVal = document.getElementById("ordersCollectedVal");
  const statusVal = document.getElementById("statusVal");

  const scoreboardBox = document.getElementById("scoreboardBox");
  const r1ScoreVal = document.getElementById("r1ScoreVal");
  const r1DistVal = document.getElementById("r1DistVal");
  const r2ScoreVal = document.getElementById("r2ScoreVal");
  const r2DistVal = document.getElementById("r2DistVal");
  const winnerBanner = document.getElementById("winnerBanner");

  const comparisonCard = document.getElementById("comparisonCard");
  const listedSeqCell = document.getElementById("listedSeqCell");
  const listedDistCell = document.getElementById("listedDistCell");
  const optSeqCell = document.getElementById("optSeqCell");
  const optDistCell = document.getElementById("optDistCell");
  const savingsBadge = document.getElementById("savingsBadge");

  const eventLog = document.getElementById("eventLog");

  let grid = createEmptyGrid();
  let station = { r: 16, c: 2 };
  let robot1Start = { r: 16, c: 1 };
  let robot2Start = { r: 16, c: 15 };
  let orders = [];

  let astar = new AStarPlanner(grid);
  let optimizer = new OrderOptimizer(astar);
  let minimaxEngine = new CompetitiveMinimax(astar);

  let activeTool = "obstacle";
  let isPointerDown = false;
  let lastPaintedKey = null;

  let simRunning = false;
  let simTimer = null;
  let simFinished = false;

  let singleQueue = [];
  let r1Pos = { ...robot1Start };
  let r1Path = [];
  let r1Expanded = [];
  let r1Dist = 0;
  let r1ExpandedTotal = 0;
  let r1Collected = 0;

  let r2Pos = { ...robot2Start };
  let r2Path = [];
  let r2Dist = 0;
  let r2ExpandedTotal = 0;
  let r2Collected = 0;
  let activeTurn = 1;
  let r1CurrentStep = null;
  let r2CurrentStep = null;

  function createEmptyGrid() {
    return Array.from({ length: ROWS }, () => Array(COLS).fill(0));
  }

  function logEvent(msg) {
    const li = document.createElement("li");
    li.textContent = msg;
    eventLog.prepend(li);
    while (eventLog.children.length > 35) {
      eventLog.removeChild(eventLog.lastChild);
    }
  }

  function setStatus(text, kind = "idle") {
    statusVal.textContent = text;
    statusVal.className = `stat-value status-${kind}`;
  }

  function sameCell(a, b) {
    return a && b && a.r === b.r && a.c === b.c;
  }

  function isReservedCell(r, c) {
    return (
      sameCell({ r, c }, station) ||
      sameCell({ r, c }, robot1Start) ||
      (modeSelect.value === "compete" && sameCell({ r, c }, robot2Start)) ||
      orders.some((o) => o.r === r && o.c === c)
    );
  }

  function loadDefaultWarehouseLayout() {
    stopSimulation();
    grid = createEmptyGrid();

    const shelfBlocks = [
      { r1: 2, r2: 5, c1: 3, c2: 4 },
      { r1: 2, r2: 5, c1: 7, c2: 8 },
      { r1: 2, r2: 5, c1: 11, c2: 12 },
      { r1: 2, r2: 5, c1: 14, c2: 15 },

      { r1: 8, r2: 12, c1: 3, c2: 4 },
      { r1: 8, r2: 12, c1: 7, c2: 8 },
      { r1: 8, r2: 12, c1: 11, c2: 12 },
      { r1: 8, r2: 12, c1: 14, c2: 15 },
    ];

    for (const b of shelfBlocks) {
      for (let r = b.r1; r <= b.r2; r++) {
        for (let c = b.c1; c <= b.c2; c++) {
          grid[r][c] = 1;
        }
      }
    }

    station = { r: 16, c: 2 };
    robot1Start = { r: 16, c: 1 };
    robot2Start = { r: 16, c: 15 };

    const sampleCoords = [
      { r: 1, c: 3 },
      { r: 6, c: 8 },
      { r: 1, c: 12 },
      { r: 13, c: 7 },
      { r: 7, c: 15 },
      { r: 14, c: 12 },
    ];

    orders = sampleCoords.map((pt, idx) => ({
      id: idx + 1,
      r: pt.r,
      c: pt.c,
      label: `O${idx + 1}`,
      collected: false,
      targetedBy: null,
    }));

    astar = new AStarPlanner(grid);
    optimizer = new OrderOptimizer(astar);
    minimaxEngine = new CompetitiveMinimax(astar);

    resetRunState(true);
    logEvent("Loaded default warehouse aisles and 6 pickup orders.");
  }

  function resetRunState(recomputeComparison = true) {
    stopSimulation();
    simFinished = false;
    winnerBanner.classList.add("hidden");

    orders.forEach((o) => {
      o.collected = false;
      o.targetedBy = null;
    });

    r1Pos = { ...robot1Start };
    r2Pos = { ...robot2Start };
    r1Path = [{ ...r1Pos }];
    r2Path = [{ ...r2Pos }];
    r1Expanded = [];
    r1Dist = 0;
    r2Dist = 0;
    r1ExpandedTotal = 0;
    r2ExpandedTotal = 0;
    r1Collected = 0;
    r2Collected = 0;
    activeTurn = 1;
    singleQueue = [];
    r1CurrentStep = null;
    r2CurrentStep = null;

    astar.invalidateCache();
    updateStatsUI();

    if (recomputeComparison) {
      updateComparisonPreview();
    }

    setStatus("Ready", "idle");
    render();
  }

  function updateComparisonPreview() {
    if (modeSelect.value === "compete") {
      comparisonCard.classList.add("hidden");
      return;
    }
    comparisonCard.classList.remove("hidden");

    if (orders.length === 0) {
      listedSeqCell.textContent = "Station only";
      listedDistCell.textContent = "—";
      optSeqCell.textContent = "Station only";
      optDistCell.textContent = "—";
      savingsBadge.textContent = "Add order points on the grid to compare route orders.";
      return;
    }

    const listedRes = optimizer.getListedOrder(robot1Start, orders, station);
    const algo = orderAlgoSelect.value;
    const optRes =
      algo === "ga"
        ? optimizer.geneticAlgorithm(robot1Start, orders, station)
        : optimizer.hillClimb(robot1Start, orders, station);

    const fmtSeq = (seq) => seq.map((i) => orders[i]?.label || `O${i + 1}`).join(" → ") + " → P";

    listedSeqCell.textContent = fmtSeq(listedRes.sequence);
    listedDistCell.textContent = listedRes.valid ? `${listedRes.distance}` : "Unreachable";

    optSeqCell.textContent = fmtSeq(optRes.sequence);
    optDistCell.textContent = optRes.valid ? `${optRes.distance}` : "Unreachable";

    if (listedRes.valid && optRes.valid) {
      const diff = listedRes.distance - optRes.distance;
      const pct = listedRes.distance > 0 ? ((diff / listedRes.distance) * 100).toFixed(1) : "0.0";
      if (diff > 0) {
        savingsBadge.textContent = `${
          algo === "ga" ? "Genetic Algorithm" : "Hill Climbing"
        } saves ${diff} steps (${pct}%) vs. listed order.`;
      } else if (diff < 0) {
        savingsBadge.textContent = `Listed order is ${Math.abs(diff)} steps shorter on this layout.`;
      } else {
        savingsBadge.textContent = `Both sequences achieve the same optimal distance (${optRes.distance}).`;
      }
    } else {
      savingsBadge.textContent = "Some order or packing station is blocked by obstacles.";
    }
  }

  function prepareSingleRobotPlan() {
    const algo = orderAlgoSelect.value;
    const optRes =
      algo === "ga"
        ? optimizer.geneticAlgorithm(robot1Start, orders, station)
        : optimizer.hillClimb(robot1Start, orders, station);

    if (!optRes.valid) {
      setStatus("Blocked", "error");
      logEvent("Cannot find complete path through all orders to Packing Station.");
      return false;
    }

    singleQueue = [];
    for (let i = 0; i < optRes.sequence.length; i++) {
      const ord = orders[optRes.sequence[i]];
      singleQueue.push({
        r: ord.r,
        c: ord.c,
        orderId: ord.id,
        stepLabel: `Order ${ord.label}`,
        isReturn: false,
      });
    }
    singleQueue.push({
      r: station.r,
      c: station.c,
      orderId: null,
      stepLabel: "Packing Station (P)",
      isReturn: true,
    });

    const seqNames = optRes.sequence.map((i) => orders[i].label).join(" → ");
    logEvent(
      `Planned via ${algo === "ga" ? "Genetic Algorithm" : "Hill Climbing"}: ${
        seqNames || "Direct to Station"
      } → P (Est. ${optRes.distance} steps).`
    );
    return true;
  }

  function stepSingleRobot() {
    if (simFinished) return;

    if (!r1CurrentStep) {
      if (singleQueue.length === 0) {
        finishSingleSimulation();
        return;
      }
      r1CurrentStep = singleQueue.shift();
      const res = astar.findPath(r1Pos, { r: r1CurrentStep.r, c: r1CurrentStep.c }, false);
      if (!res.found) {
        stopSimulation();
        setStatus("Blocked", "error");
        logEvent(`Path blocked to ${r1CurrentStep.stepLabel}.`);
        return;
      }
      r1Expanded = res.expandedNodes;
      r1ExpandedTotal += res.expandedCount;
      r1CurrentStep.remainingSteps = res.path.slice(1);
    }

    if (r1CurrentStep.remainingSteps.length > 0) {
      const nextCell = r1CurrentStep.remainingSteps.shift();
      r1Pos = { ...nextCell };
      r1Path.push({ ...r1Pos });
      r1Dist += 1;
    }

    if (r1CurrentStep.remainingSteps.length === 0) {
      if (r1CurrentStep.orderId != null) {
        const picked = orders.find((o) => o.id === r1CurrentStep.orderId);
        if (picked && !picked.collected) {
          picked.collected = true;
          r1Collected += 1;
          logEvent(`Collected order ${picked.label} at (${picked.r}, ${picked.c}).`);
        }
      } else if (r1CurrentStep.isReturn) {
        logEvent(`Returned to Packing Station at (${station.r}, ${station.c}).`);
      }
      r1CurrentStep = null;
    }

    updateStatsUI();
    render();

    if (!r1CurrentStep && singleQueue.length === 0) {
      finishSingleSimulation();
    }
  }

  function finishSingleSimulation() {
    stopSimulation();
    simFinished = true;
    setStatus("Completed", "done");
    updateStatsUI();
    render();
  }

  function getAvailableCompetitiveOrders() {
    return orders.filter(
      (o) =>
        !o.collected &&
        (!r1CurrentStep || r1CurrentStep.orderId !== o.id) &&
        (!r2CurrentStep || r2CurrentStep.orderId !== o.id)
    );
  }

  function stepCompetitiveMode() {
    if (simFinished) return;

    const anyRemaining = orders.some((o) => !o.collected);
    if (!anyRemaining && !r1CurrentStep && !r2CurrentStep) {
      finishCompetitiveSimulation();
      return;
    }

    const depth = parseInt(depthSelect.value, 10) || 3;

    if (activeTurn === 1 && !r1CurrentStep) {
      const candidates = getAvailableCompetitiveOrders();
      if (candidates.length > 0) {
        const choice = minimaxEngine.chooseNextOrder(
          r1Pos,
          r2Pos,
          r1Collected,
          r2Collected,
          candidates,
          1,
          depth
        );
        r1ExpandedTotal += choice.expandedCount;

        if (choice.order) {
          const pathRes = astar.findPath(r1Pos, { r: choice.order.r, c: choice.order.c }, false);
          r1Expanded = pathRes.expandedNodes;
          r1ExpandedTotal += pathRes.expandedCount;
          if (pathRes.found) {
            r1CurrentStep = {
              orderId: choice.order.id,
              label: choice.order.label,
              remainingSteps: pathRes.path.slice(1),
            };
            logEvent(
              `🤖 Robot 1 (MAX) heading to ${choice.order.label} via Minimax α-β (${choice.expandedCount} nodes).`
            );
          } else {
            choice.order.collected = true;
          }
        }
      }
    } else if (activeTurn === 2 && !r2CurrentStep) {
      const candidates = getAvailableCompetitiveOrders();
      if (candidates.length > 0) {
        const choice = minimaxEngine.chooseNextOrder(
          r1Pos,
          r2Pos,
          r1Collected,
          r2Collected,
          candidates,
          2,
          depth
        );
        r2ExpandedTotal += choice.expandedCount;

        if (choice.order) {
          const pathRes = astar.findPath(r2Pos, { r: choice.order.r, c: choice.order.c }, false);
          r2ExpandedTotal += pathRes.expandedCount;
          if (pathRes.found) {
            r2CurrentStep = {
              orderId: choice.order.id,
              label: choice.order.label,
              remainingSteps: pathRes.path.slice(1),
            };
            logEvent(
              `🦾 Robot 2 (MIN) heading to ${choice.order.label} via Minimax α-β (${choice.expandedCount} nodes).`
            );
          } else {
            choice.order.collected = true;
          }
        }
      }
    }

    if (activeTurn === 1 && r1CurrentStep) {
      if (r1CurrentStep.remainingSteps.length > 0) {
        r1Pos = { ...r1CurrentStep.remainingSteps.shift() };
        r1Path.push({ ...r1Pos });
        r1Dist += 1;
      }
      if (r1CurrentStep.remainingSteps.length === 0) {
        const picked = orders.find((o) => o.id === r1CurrentStep.orderId);
        if (picked && !picked.collected) {
          picked.collected = true;
          r1Collected += 1;
          logEvent(`🤖 Robot 1 collected order ${picked.label}!`);
        }
        r1CurrentStep = null;
      }
      activeTurn = 2;
    } else if (activeTurn === 2 && r2CurrentStep) {
      if (r2CurrentStep.remainingSteps.length > 0) {
        r2Pos = { ...r2CurrentStep.remainingSteps.shift() };
        r2Path.push({ ...r2Pos });
        r2Dist += 1;
      }
      if (r2CurrentStep.remainingSteps.length === 0) {
        const picked = orders.find((o) => o.id === r2CurrentStep.orderId);
        if (picked && !picked.collected) {
          picked.collected = true;
          r2Collected += 1;
          logEvent(`🦾 Robot 2 collected order ${picked.label}!`);
        }
        r2CurrentStep = null;
      }
      activeTurn = 1;
    } else {
      activeTurn = activeTurn === 1 ? 2 : 1;
    }

    updateStatsUI();
    render();

    if (orders.every((o) => o.collected) && !r1CurrentStep && !r2CurrentStep) {
      finishCompetitiveSimulation();
    }
  }

  function finishCompetitiveSimulation() {
    stopSimulation();
    simFinished = true;
    setStatus("Finished", "done");

    winnerBanner.classList.remove("hidden");
    if (r1Collected > r2Collected) {
      winnerBanner.textContent = `🏆 Robot 1 Wins (${r1Collected} vs ${r2Collected} orders)!`;
      logEvent(`🏆 Winner: Robot 1 with ${r1Collected} orders.`);
    } else if (r2Collected > r1Collected) {
      winnerBanner.textContent = `🏆 Robot 2 Wins (${r2Collected} vs ${r1Collected} orders)!`;
      logEvent(`🏆 Winner: Robot 2 with ${r2Collected} orders.`);
    } else {
      winnerBanner.textContent = `🤝 Tie Game (${r1Collected} orders each)!`;
      logEvent(`🤝 Competition ended in a tie (${r1Collected} each).`);
    }

    updateStatsUI();
    render();
  }

  function startSimulation() {
    if (simRunning) {
      stopSimulation();
      return;
    }

    if (simFinished) {
      resetRunState(false);
    }

    if (modeSelect.value === "single") {
      if (singleQueue.length === 0 && !r1CurrentStep) {
        const ok = prepareSingleRobotPlan();
        if (!ok) return;
      }
    } else {
      if (orders.length === 0) {
        logEvent("Add at least one order point for the two robots to compete.");
        return;
      }
    }

    simRunning = true;
    startBtn.textContent = "⏸ Pause";
    setStatus("Running", "running");

    const intervalMs = parseInt(speedRange.value, 10) || 90;
    simTimer = setInterval(() => {
      if (modeSelect.value === "single") {
        stepSingleRobot();
      } else {
        stepCompetitiveMode();
      }
    }, intervalMs);
  }

  function stopSimulation() {
    simRunning = false;
    if (simTimer) {
      clearInterval(simTimer);
      simTimer = null;
    }
    startBtn.textContent = "▶ Start Simulation";
    if (!simFinished && statusVal.textContent === "Running") {
      setStatus("Paused", "idle");
    }
  }

  function stepOnce() {
    if (simRunning) stopSimulation();
    if (simFinished) resetRunState(false);

    if (modeSelect.value === "single") {
      if (singleQueue.length === 0 && !r1CurrentStep) {
        if (!prepareSingleRobotPlan()) return;
      }
      setStatus("Stepping", "running");
      stepSingleRobot();
    } else {
      if (orders.length === 0) {
        logEvent("Add at least one order point first.");
        return;
      }
      setStatus("Stepping", "running");
      stepCompetitiveMode();
    }
  }

  function updateStatsUI() {
    const collectedCount = orders.filter((o) => o.collected).length;
    ordersCollectedVal.textContent = `${collectedCount} / ${orders.length}`;

    if (modeSelect.value === "compete") {
      scoreboardBox.classList.remove("hidden");
      totalDistanceVal.textContent = `${r1Dist + r2Dist}`;
      expandedNodesVal.textContent = `${r1ExpandedTotal + r2ExpandedTotal}`;

      r1ScoreVal.textContent = `${r1Collected} orders`;
      r1DistVal.textContent = `Dist: ${r1Dist}`;
      r2ScoreVal.textContent = `${r2Collected} orders`;
      r2DistVal.textContent = `Dist: ${r2Dist}`;
    } else {
      scoreboardBox.classList.add("hidden");
      totalDistanceVal.textContent = `${r1Dist}`;
      expandedNodesVal.textContent = `${r1ExpandedTotal}`;
    }
  }

  function applyToolAtCell(r, c) {
    if (r < 0 || r >= ROWS || c < 0 || c >= COLS) return;

    if (activeTool === "obstacle") {
      if (isReservedCell(r, c)) return;
      grid[r][c] = 1;
    } else if (activeTool === "erase") {
      grid[r][c] = 0;
      const idx = orders.findIndex((o) => o.r === r && o.c === c);
      if (idx !== -1) {
        orders.splice(idx, 1);
        orders.forEach((o, i) => {
          o.id = i + 1;
          o.label = `O${i + 1}`;
        });
      }
    } else if (activeTool === "order") {
      if (sameCell({ r, c }, station) || sameCell({ r, c }, robot1Start) || sameCell({ r, c }, robot2Start)) {
        return;
      }
      if (orders.some((o) => o.r === r && o.c === c)) return;
      grid[r][c] = 0;
      const num = orders.length + 1;
      orders.push({ id: num, r, c, label: `O${num}`, collected: false, targetedBy: null });
    } else if (activeTool === "station") {
      if (sameCell({ r, c }, robot1Start) || sameCell({ r, c }, robot2Start)) return;
      grid[r][c] = 0;
      orders = orders.filter((o) => !(o.r === r && o.c === c));
      station = { r, c };
    } else if (activeTool === "robot1") {
      if (sameCell({ r, c }, station)) return;
      grid[r][c] = 0;
      orders = orders.filter((o) => !(o.r === r && o.c === c));
      robot1Start = { r, c };
    } else if (activeTool === "robot2") {
      if (sameCell({ r, c }, station)) return;
      grid[r][c] = 0;
      orders = orders.filter((o) => !(o.r === r && o.c === c));
      robot2Start = { r, c };
    }

    resetRunState(true);
  }

  function getCellFromPointer(evt) {
    const rect = canvas.getBoundingClientRect();
    const scaleX = canvas.width / rect.width;
    const scaleY = canvas.height / rect.height;
    const x = (evt.clientX - rect.left) * scaleX;
    const y = (evt.clientY - rect.top) * scaleY;
    return {
      r: Math.floor(y / CELL_SIZE),
      c: Math.floor(x / CELL_SIZE),
    };
  }

  function fillRoundRect(x, y, w, h, radius) {
    const r = Math.min(radius, w / 2, h / 2);
    ctx.beginPath();
    ctx.moveTo(x + r, y);
    ctx.arcTo(x + w, y, x + w, y + h, r);
    ctx.arcTo(x + w, y + h, x, y + h, r);
    ctx.arcTo(x, y + h, x, y, r);
    ctx.arcTo(x, y, x + w, y, r);
    ctx.closePath();
    ctx.fill();
  }

  function render() {
    ctx.clearRect(0, 0, canvas.width, canvas.height);

    for (let r = 0; r < ROWS; r++) {
      for (let c = 0; c < COLS; c++) {
        const x = c * CELL_SIZE;
        const y = r * CELL_SIZE;

        ctx.fillStyle = grid[r][c] === 1 ? "#334155" : "#0f172a";
        ctx.fillRect(x, y, CELL_SIZE, CELL_SIZE);

        if (grid[r][c] === 1) {
          ctx.strokeStyle = "#475569";
          ctx.lineWidth = 1;
          ctx.strokeRect(x + 2, y + 2, CELL_SIZE - 4, CELL_SIZE - 4);
        }

        ctx.strokeStyle = "rgba(148, 163, 184, 0.12)";
        ctx.lineWidth = 1;
        ctx.strokeRect(x, y, CELL_SIZE, CELL_SIZE);
      }
    }

    if (showExpandedCheck.checked && r1Expanded.length > 0) {
      ctx.fillStyle = "rgba(129, 140, 248, 0.28)";
      for (const node of r1Expanded) {
        ctx.fillRect(
          node.c * CELL_SIZE + 5,
          node.r * CELL_SIZE + 5,
          CELL_SIZE - 10,
          CELL_SIZE - 10
        );
      }
    }

    if (r1Path.length > 1) {
      drawPath(r1Path, "#38bdf8", 3.5);
    }

    if (modeSelect.value === "compete" && r2Path.length > 1) {
      drawPath(r2Path, "#f43f5e", 3.5);
    }

    drawBadgeCell(station.r, station.c, "#22c55e", "#052e16", "P");

    for (const ord of orders) {
      const bg = ord.collected ? "rgba(245, 158, 11, 0.25)" : "#f59e0b";
      const fg = ord.collected ? "#fcd34d" : "#1c1917";
      drawBadgeCell(ord.r, ord.c, bg, fg, ord.label);
    }

    drawRobot(r1Pos.r, r1Pos.c, "#38bdf8", "R1");

    if (modeSelect.value === "compete") {
      drawRobot(r2Pos.r, r2Pos.c, "#f43f5e", "R2");
    }
  }

  function drawPath(pathArr, color, width) {
    ctx.save();
    ctx.strokeStyle = color;
    ctx.lineWidth = width;
    ctx.lineCap = "round";
    ctx.lineJoin = "round";
    ctx.beginPath();
    pathArr.forEach((pt, i) => {
      const cx = pt.c * CELL_SIZE + CELL_SIZE / 2;
      const cy = pt.r * CELL_SIZE + CELL_SIZE / 2;
      if (i === 0) ctx.moveTo(cx, cy);
      else ctx.lineTo(cx, cy);
    });
    ctx.stroke();
    ctx.restore();
  }

  function drawBadgeCell(r, c, fill, textColor, label) {
    const pad = 4;
    const x = c * CELL_SIZE + pad;
    const y = r * CELL_SIZE + pad;
    const size = CELL_SIZE - pad * 2;

    ctx.fillStyle = fill;
    fillRoundRect(x, y, size, size, 6);

    ctx.fillStyle = textColor;
    ctx.font = "bold 11px sans-serif";
    ctx.textAlign = "center";
    ctx.textBaseline = "middle";
    ctx.fillText(label, c * CELL_SIZE + CELL_SIZE / 2, r * CELL_SIZE + CELL_SIZE / 2 + 0.5);
  }

  function drawRobot(r, c, color, tag) {
    const cx = c * CELL_SIZE + CELL_SIZE / 2;
    const cy = r * CELL_SIZE + CELL_SIZE / 2;
    const radius = CELL_SIZE * 0.36;

    ctx.save();
    ctx.fillStyle = color;
    ctx.beginPath();
    ctx.arc(cx, cy, radius, 0, Math.PI * 2);
    ctx.fill();

    ctx.lineWidth = 2;
    ctx.strokeStyle = "#ffffff";
    ctx.stroke();

    ctx.fillStyle = "#061024";
    ctx.font = "bold 10px sans-serif";
    ctx.textAlign = "center";
    ctx.textBaseline = "middle";
    ctx.fillText(tag, cx, cy + 0.5);
    ctx.restore();
  }

  document.querySelectorAll(".tool-btn[data-tool]").forEach((btn) => {
    btn.addEventListener("click", () => {
      document.querySelectorAll(".tool-btn[data-tool]").forEach((b) => b.classList.remove("active"));
      btn.classList.add("active");
      activeTool = btn.dataset.tool;
    });
  });

  clearOrdersBtn.addEventListener("click", () => {
    orders = [];
    resetRunState(true);
    logEvent("Cleared all pickup orders.");
  });

  presetBtn.addEventListener("click", () => {
    loadDefaultWarehouseLayout();
  });

  startBtn.addEventListener("click", startSimulation);
  stepBtn.addEventListener("click", stepOnce);
  resetBtn.addEventListener("click", () => {
    resetRunState(true);
    logEvent("Simulation reset.");
  });

  modeSelect.addEventListener("change", () => {
    const isCompete = modeSelect.value === "compete";
    singleAlgoGroup.classList.toggle("hidden", isCompete);
    minimaxGroup.classList.toggle("hidden", !isCompete);
    resetRunState(true);
    logEvent(
      isCompete
        ? "Switched to Competitive 2-Robot Mode (Minimax + Alpha-Beta Pruning)."
        : "Switched to Single Robot Order Optimization Mode."
    );
  });

  orderAlgoSelect.addEventListener("change", () => {
    resetRunState(true);
    logEvent(
      `Order optimizer set to ${
        orderAlgoSelect.value === "ga" ? "Genetic Algorithm" : "Hill Climbing"
      }.`
    );
  });

  speedRange.addEventListener("input", () => {
    speedValue.textContent = `${speedRange.value} ms`;
    if (simRunning) {
      stopSimulation();
      startSimulation();
    }
  });

  showExpandedCheck.addEventListener("change", render);

  canvas.addEventListener("pointerdown", (e) => {
    isPointerDown = true;
    const { r, c } = getCellFromPointer(e);
    lastPaintedKey = `${r},${c}`;
    applyToolAtCell(r, c);
  });

  canvas.addEventListener("pointermove", (e) => {
    const { r, c } = getCellFromPointer(e);
    if (r >= 0 && r < ROWS && c >= 0 && c < COLS) {
      coordReadout.textContent = `Cell: (${r}, ${c})`;
    }
    if (!isPointerDown) return;
    if (activeTool !== "obstacle" && activeTool !== "erase") return;
    const key = `${r},${c}`;
    if (key !== lastPaintedKey) {
      lastPaintedKey = key;
      applyToolAtCell(r, c);
    }
  });

  window.addEventListener("pointerup", () => {
    isPointerDown = false;
    lastPaintedKey = null;
  });

  loadDefaultWarehouseLayout();
})();