import heapq
import random


# ==========================================
# 1. Manhattan Distance
# ==========================================

def manhattan_distance(a, b):
    return abs(a[0] - b[0]) + abs(a[1] - b[1])


# ==========================================
# 2. Check Walkable Position
# ==========================================

def is_walkable(grid, pos, extra_blocked=None):

    if not grid or not grid[0]:
        return False

    rows = len(grid)
    cols = len(grid[0])

    r, c = pos

    if not (0 <= r < rows and 0 <= c < cols):
        return False

    if grid[r][c] == 1:
        return False

    if extra_blocked and pos in extra_blocked:
        return False

    return True


# ==========================================
# 3. Get Neighbors
# ==========================================

def get_neighbors(grid, pos, extra_blocked=None):

    r, c = pos

    candidates = [
        (r - 1, c),
        (r + 1, c),
        (r, c - 1),
        (r, c + 1)
    ]

    return [
        nxt for nxt in candidates
        if is_walkable(grid, nxt, extra_blocked)
    ]


# ==========================================
# 4. A* Algorithm
# ==========================================

def astar_grid(grid, start, goal, extra_blocked=None):

    if not is_walkable(grid, start, extra_blocked):
        return [], float("inf"), 0

    if not is_walkable(grid, goal, extra_blocked):
        return [], float("inf"), 0

    if start == goal:
        return [start], 0, 0

    pq = [
        (manhattan_distance(start, goal), 0, start)
    ]

    g_score = {start: 0}
    parent = {start: None}

    closed = set()
    expanded = 0

    while pq:

        _, g, curr = heapq.heappop(pq)

        if curr in closed:
            continue

        closed.add(curr)
        expanded += 1

        if curr == goal:

            path = []
            node = curr

            while node is not None:
                path.append(node)
                node = parent[node]

            path.reverse()

            return path, g, expanded

        for nb in get_neighbors(grid, curr, extra_blocked):

            if nb in closed:
                continue

            tentative_g = g + 1

            if nb not in g_score or tentative_g < g_score[nb]:

                g_score[nb] = tentative_g
                parent[nb] = curr

                f = tentative_g + manhattan_distance(nb, goal)

                heapq.heappush(
                    pq, (f, tentative_g, nb)
                )

    return [], float("inf"), expanded


# ==========================================
# 5. Route Distance and Paths
# ==========================================

def route_distance_and_paths(
    grid, station, order_sequence, extra_blocked=None
):

    waypoints = [station] + list(order_sequence) + [station]

    total_cost = 0
    total_expanded = 0
    combined_path = []

    for i in range(len(waypoints) - 1):

        seg_path, seg_cost, seg_exp = astar_grid(
            grid,
            waypoints[i],
            waypoints[i + 1],
            extra_blocked
        )

        total_expanded += seg_exp

        if not seg_path:
            return float("inf"), total_expanded, []

        total_cost += seg_cost

        if not combined_path:
            combined_path.extend(seg_path)
        else:
            combined_path.extend(seg_path[1:])

    return total_cost, total_expanded, combined_path


# ==========================================
# 6. Hill Climbing
# ==========================================

def hill_climbing_order(
    grid,
    station,
    orders,
    restarts=15,
    max_no_improve=40,
    extra_blocked=None
):

    if len(orders) <= 1:

        cost, exp, path = route_distance_and_paths(
            grid, station, orders, extra_blocked
        )

        return list(orders), cost, exp, path

    best_global_order = list(orders)

    best_global_cost, _, best_global_path = route_distance_and_paths(
        grid, station, best_global_order, extra_blocked
    )

    total_expanded = 0

    rng = random.Random(42)

    for restart in range(restarts):

        curr_order = list(orders)

        if restart > 0:
            rng.shuffle(curr_order)

        curr_cost, curr_exp, curr_path = route_distance_and_paths(
            grid, station, curr_order, extra_blocked
        )

        total_expanded += curr_exp

        no_improve = 0

        while no_improve < max_no_improve:

            best_neighbor = None
            best_neighbor_cost = curr_cost
            best_neighbor_path = None

            n = len(curr_order)

            for i in range(n):

                for j in range(i + 1, n):

                    cand = list(curr_order)

                    cand[i], cand[j] = cand[j], cand[i]

                    c_cost, c_exp, c_path = route_distance_and_paths(
                        grid, station, cand, extra_blocked
                    )

                    total_expanded += c_exp

                    if c_cost < best_neighbor_cost:

                        best_neighbor_cost = c_cost
                        best_neighbor = cand
                        best_neighbor_path = c_path

            if best_neighbor is not None:

                curr_order = best_neighbor
                curr_cost = best_neighbor_cost
                curr_path = best_neighbor_path

                no_improve = 0

            else:
                no_improve += 1

        if curr_cost < best_global_cost:

            best_global_cost = curr_cost
            best_global_order = list(curr_order)
            best_global_path = curr_path

    return (
        best_global_order,
        best_global_cost,
        total_expanded,
        best_global_path
    )


# ==========================================
# 7. Minimax with Alpha-Beta Pruning
# ==========================================

def _minimax_ab_orders(
    grid,
    pos_a,
    pos_b,
    remaining_orders,
    score_a,
    score_b,
    depth,
    alpha,
    beta,
    maximizing_a
):

    if depth == 0 or not remaining_orders:

        eval_score = (score_a - score_b) * 100.0

        if remaining_orders:

            distances_a = [
                astar_grid(grid, pos_a, o)[1]
                for o in remaining_orders
            ]

            distances_b = [
                astar_grid(grid, pos_b, o)[1]
                for o in remaining_orders
            ]

            min_a = min(distances_a)
            min_b = min(distances_b)

            if min_a != float("inf") and min_b != float("inf"):
                eval_score += (min_b - min_a) * 2.0
            elif min_a != float("inf"):
                eval_score += 2.0
            elif min_b != float("inf"):
                eval_score -= 2.0

        return eval_score, None

    if maximizing_a:

        best_val = float("-inf")
        best_target = None

        for idx, target in enumerate(remaining_orders):

            _, dist, _ = astar_grid(grid, pos_a, target)

            if dist == float("inf"):
                continue

            next_orders = (
                remaining_orders[:idx] +
                remaining_orders[idx + 1:]
            )

            val, _ = _minimax_ab_orders(
                grid,
                target,
                pos_b,
                next_orders,
                score_a + 1,
                score_b,
                depth - 1,
                alpha,
                beta,
                False
            )

            val -= dist * 0.5

            if val > best_val:

                best_val = val
                best_target = target

            alpha = max(alpha, best_val)

            if beta <= alpha:
                break

        if best_target is None:
            return (score_a - score_b) * 100.0, None

        return best_val, best_target

    else:

        best_val = float("inf")
        best_target = None

        for idx, target in enumerate(remaining_orders):

            _, dist, _ = astar_grid(grid, pos_b, target)

            if dist == float("inf"):
                continue

            next_orders = (
                remaining_orders[:idx] +
                remaining_orders[idx + 1:]
            )

            val, _ = _minimax_ab_orders(
                grid,
                pos_a,
                target,
                next_orders,
                score_a,
                score_b + 1,
                depth - 1,
                alpha,
                beta,
                True
            )

            val += dist * 0.5

            if val < best_val:

                best_val = val
                best_target = target

            beta = min(beta, best_val)

            if beta <= alpha:
                break

        if best_target is None:
            return (score_a - score_b) * 100.0, None

        return best_val, best_target


# ==========================================
# 8. Choose Next Order using Minimax
# ==========================================

def choose_next_order_minimax(
    grid,
    pos_a,
    pos_b,
    remaining_orders,
    score_a,
    score_b,
    depth=3,
    maximizing_a=True
):

    if not remaining_orders:
        return None

    _, target = _minimax_ab_orders(
        grid,
        pos_a,
        pos_b,
        list(remaining_orders),
        score_a,
        score_b,
        depth,
        float("-inf"),
        float("inf"),
        maximizing_a
    )

    return target


# ==========================================
# 9. Main Program
# ==========================================

def main():

    # 0 = Empty Cell
    # 1 = Shelf / Obstacle

    grid = [
        [0, 0, 0, 1, 0, 0, 0, 0, 0, 0],
        [0, 0, 0, 1, 0, 0, 0, 1, 0, 0],
        [0, 0, 0, 0, 0, 0, 0, 1, 0, 0],
        [1, 1, 0, 0, 0, 0, 0, 0, 0, 0],
        [0, 0, 0, 1, 0, 1, 0, 0, 0, 0],
        [0, 0, 0, 0, 0, 0, 0, 0, 0, 0],
        [0, 0, 1, 0, 0, 0, 0, 0, 0, 0],
        [0, 0, 0, 0, 0, 0, 0, 0, 0, 0]
    ]

    station = (0, 0)

    orders = [
        (1, 5),
        (5, 8),
        (6, 3)
    ]

    # A* Test

    print("\n========== A* SEARCH ==========")

    path, cost, expanded = astar_grid(
        grid, station, orders[0]
    )

    print("Path:", path)
    print("Path Cost:", cost)
    print("Expanded Nodes:", expanded)

    # Hill Climbing Test

    print("\n========== HILL CLIMBING ==========")

    best_order, best_cost, expanded, best_path = (
        hill_climbing_order(
            grid,
            station,
            orders,
            restarts=15,
            max_no_improve=40
        )
    )

    print("Best Order:", best_order)
    print("Total Distance:", best_cost)
    print("Total Expanded Nodes:", expanded)
    print("Best Path:", best_path)

    # Minimax Test

    print("\n========== MINIMAX ==========")

    pos_a = (0, 0)
    pos_b = (7, 9)

    score_a = 0
    score_b = 0

    next_order = choose_next_order_minimax(
        grid,
        pos_a,
        pos_b,
        orders,
        score_a,
        score_b,
        depth=3,
        maximizing_a=True
    )

    print("Robot A Next Order:", next_order)


# ==========================================
# Run Program
# ==========================================

if __name__ == "__main__":
    main()