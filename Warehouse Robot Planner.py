import tkinter as tk
from tkinter import ttk, messagebox
from Warehouse_Algorithms import (
    astar_grid,
    route_distance_and_paths,
    hill_climbing_order,
    choose_next_order_minimax,
)


def create_warehouse_grid(rows=18, cols=18):
    """0 = free floor, 1 = shelf / obstacle."""
    grid = [[0 for _ in range(cols)] for _ in range(rows)]

    # Shelf blocks arranged like aisles in a warehouse
    shelf_rows = [3, 4, 8, 9, 13, 14]
    for r in shelf_rows:
        for c in range(2, cols - 2):
            if c not in (6, 11):  # Leave vertical aisles open
                grid[r][c] = 1

    # A couple of extra obstacles
    grid[6][5] = 1
    grid[11][12] = 1
    return grid


class WarehouseApp:
    def __init__(self, root):
        self.root = root
        self.root.title("Warehouse Robot Planner (IS Mini Project - Idea 2)")
        self.root.geometry("1160x740")

        self.rows = 18
        self.cols = 18
        self.cell_size = 34

        self.grid = create_warehouse_grid(self.rows, self.cols)
        self.station = (16, 1)  # Packing station (row, col)
        self.default_orders = [(2, 7), (5, 13), (7, 4), (10, 15), (12, 7), (15, 12)]
        self.orders = list(self.default_orders)

        # Single-robot animation state
        self.anim_path = []
        self.anim_idx = 0
        self.robot_pos = self.station
        self.anim_job = None

        # Two-robot competition state
        self.comp_active = False
        self.comp_orders = list(self.default_orders)
        self.bot_a_pos = self.station
        self.bot_b_pos = (16, 16)
        self.bot_a_path = []
        self.bot_b_path = []
        self.bot_a_score = 0
        self.bot_b_score = 0
        self.comp_turn = "A"
        self.comp_job = None

        self.status_var = tk.StringVar(
            value="Click any floor/shelf cell (except Station/Orders) to toggle an obstacle."
        )
        self.comparison_var = tk.StringVar(value="Simple Order Cost: - | Hill Climbing Cost: -")
        self.metrics_var = tk.StringVar(value="A* Expanded Nodes: - | HC Expanded Nodes: -")
        self.comp_var = tk.StringVar(value="Robot A: 0 orders | Robot B: 0 orders")

        self._build_ui()
        self.draw_grid()

    def _build_ui(self):
        left = tk.Frame(self.root, padx=10, pady=10)
        left.pack(side=tk.LEFT, fill=tk.BOTH, expand=True)

        right = tk.Frame(self.root, width=390, padx=12, pady=10, bg="#f8fafc")
        right.pack(side=tk.RIGHT, fill=tk.Y)
        right.pack_propagate(False)

        canvas_w = self.cols * self.cell_size
        canvas_h = self.rows * self.cell_size
        self.canvas = tk.Canvas(left, width=canvas_w, height=canvas_h, bg="white", highlightthickness=1, highlightbackground="#cbd5e1")
        self.canvas.pack()
        self.canvas.bind("<Button-1>", self.on_click_cell)

        # Legend
        tk.Label(
            left,
            text="Blue = Packing Station | Orange = Order Pickup | Dark Gray = Shelf/Obstacle | Green = Single Robot | Purple/Teal = Competing Robots",
            font=("Arial", 9),
            fg="#334155",
        ).pack(anchor="w", pady=(6, 0))

        # --- Single Robot Section ---
        tk.Label(right, text="Single Robot Planner (A* + Hill Climbing)", font=("Arial", 12, "bold"), bg="#f8fafc").pack(anchor="w")

        row1 = tk.Frame(right, bg="#f8fafc")
        row1.pack(fill=tk.X, pady=(8, 4))
        tk.Button(row1, text="Compare & Animate", bg="#1d4ed8", fg="white", command=self.run_single_robot).pack(
            side=tk.LEFT, expand=True, fill=tk.X, padx=(0, 4)
        )
        tk.Button(row1, text="Reset Layout", bg="#475569", fg="white", command=self.reset_all).pack(
            side=tk.LEFT, expand=True, fill=tk.X, padx=(4, 0)
        )

        tk.Label(right, textvariable=self.comparison_var, font=("Arial", 9, "bold"), bg="#e2e8f0", padx=6, pady=6, anchor="w").pack(
            fill=tk.X, pady=3
        )
        tk.Label(right, textvariable=self.metrics_var, font=("Arial", 9), bg="#e2e8f0", padx=6, pady=6, anchor="w").pack(
            fill=tk.X, pady=3
        )

        ttk.Separator(right, orient=tk.HORIZONTAL).pack(fill=tk.X, pady=10)

        # --- Two Robots Competition (Minimax + Alpha-Beta) ---
        tk.Label(right, text="Two Robots Race (Minimax + Alpha-Beta)", font=("Arial", 12, "bold"), bg="#f8fafc").pack(anchor="w")

        row2 = tk.Frame(right, bg="#f8fafc")
        row2.pack(fill=tk.X, pady=(8, 4))
        tk.Button(row2, text="Start Robot Race", bg="#0f766e", fg="white", command=self.start_competition).pack(
            side=tk.LEFT, expand=True, fill=tk.X, padx=(0, 4)
        )
        tk.Button(row2, text="Stop Race", bg="#b91c1c", fg="white", command=self.stop_loops).pack(
            side=tk.LEFT, expand=True, fill=tk.X, padx=(4, 0)
        )

        tk.Label(right, textvariable=self.comp_var, font=("Arial", 9, "bold"), bg="#dcfce7", padx=6, pady=6, anchor="w").pack(
            fill=tk.X, pady=3
        )

        tk.Label(
            right,
            textvariable=self.status_var,
            wraplength=360,
            justify="left",
            font=("Arial", 9),
            bg="#f1f5f9",
            fg="#0f172a",
            padx=8,
            pady=8,
        ).pack(fill=tk.X, pady=(10, 0))

    def stop_loops(self):
        if self.anim_job is not None:
            self.root.after_cancel(self.anim_job)
            self.anim_job = None
        if self.comp_job is not None:
            self.root.after_cancel(self.comp_job)
            self.comp_job = None
        self.comp_active = False

    def on_click_cell(self, event):
        c = event.x // self.cell_size
        r = event.y // self.cell_size
        if not (0 <= r < self.rows and 0 <= c < self.cols):
            return
        cell = (r, c)
        if cell == self.station or cell in self.orders or cell in self.comp_orders:
            messagebox.showinfo("Info", "Cannot toggle obstacle on Station or active Order cells.")
            return

        self.grid[r][c] = 0 if self.grid[r][c] == 1 else 1
        self.draw_grid()

    def run_single_robot(self):
        self.stop_loops()
        self.robot_pos = self.station

        simple_cost, simple_exp, simple_path = route_distance_and_paths(self.grid, self.station, self.orders)
        hc_order, hc_cost, hc_exp, hc_path = hill_climbing_order(self.grid, self.station, self.orders)

        if not hc_path or hc_cost == float("inf"):
            self.status_var.set("No valid path found! Some orders or station are blocked.")
            self.draw_grid()
            return

        s_str = "Unreachable" if simple_cost == float("inf") else f"{simple_cost} steps"
        self.comparison_var.set(f"Simple Order: {s_str} | Hill Climbing: {hc_cost} steps")
        self.metrics_var.set(f"Simple Expanded: {simple_exp} | HC Total Expanded: {hc_exp}")
        self.status_var.set(f"HC Visit Order: {hc_order}")

        self.anim_path = hc_path
        self.anim_idx = 0
        self._step_single_anim()

    def _step_single_anim(self):
        if self.anim_idx < len(self.anim_path):
            self.robot_pos = self.anim_path[self.anim_idx]
            self.anim_idx += 1
            self.draw_grid()
            self.anim_job = self.root.after(90, self._step_single_anim)
        else:
            self.anim_job = None
            self.status_var.set("Single robot finished collecting orders and returned to station!")

    def start_competition(self):
        self.stop_loops()
        self.comp_active = True
        self.comp_orders = list(self.default_orders)
        self.bot_a_pos = self.station
        self.bot_b_pos = (16, 16) if self.grid[16][16] == 0 else (15, 16)
        self.bot_a_path = []
        self.bot_b_path = []
        self.bot_a_score = 0
        self.bot_b_score = 0
        self.comp_turn = "A"
        self._assign_next_targets()
        self._step_competition()

    def _assign_next_targets(self):
        if not self.comp_orders:
            return
        if not self.bot_a_path:
            target_a = choose_next_order_minimax(
                self.grid,
                self.bot_a_pos,
                self.bot_b_pos,
                self.comp_orders,
                self.bot_a_score,
                self.bot_b_score,
                depth=3,
                maximizing_a=True,
            )
            if target_a:
                p, _, _ = astar_grid(self.grid, self.bot_a_pos, target_a)
                self.bot_a_path = p[1:] if len(p) > 1 else []

        if not self.bot_b_path and self.comp_orders:
            target_b = choose_next_order_minimax(
                self.grid,
                self.bot_a_pos,
                self.bot_b_pos,
                self.comp_orders,
                self.bot_a_score,
                self.bot_b_score,
                depth=3,
                maximizing_a=False,
            )
            if target_b:
                p, _, _ = astar_grid(self.grid, self.bot_b_pos, target_b)
                self.bot_b_path = p[1:] if len(p) > 1 else []

    def _step_competition(self):
        if not self.comp_active:
            return

        if not self.comp_orders:
            winner = "Robot A wins!" if self.bot_a_score > self.bot_b_score else (
                "Robot B wins!" if self.bot_b_score > self.bot_a_score else "It's a tie!"
            )
            self.comp_var.set(f"Robot A: {self.bot_a_score} orders | Robot B: {self.bot_b_score} orders")
            self.status_var.set(f"All orders collected! {winner}")
            self.comp_active = False
            self.draw_grid()
            return

        self._assign_next_targets()

        if self.bot_a_path:
            self.bot_a_pos = self.bot_a_path.pop(0)
            if self.bot_a_pos in self.comp_orders:
                self.comp_orders.remove(self.bot_a_pos)
                self.bot_a_score += 1
                self.bot_a_path = []

        if self.comp_orders and self.bot_b_path:
            self.bot_b_pos = self.bot_b_path.pop(0)
            if self.bot_b_pos in self.comp_orders:
                self.comp_orders.remove(self.bot_b_pos)
                self.bot_b_score += 1
                self.bot_b_path = []

        self.comp_var.set(f"Robot A: {self.bot_a_score} orders | Robot B: {self.bot_b_score} orders")
        self.status_var.set(f"Remaining orders: {len(self.comp_orders)} | Race in progress...")
        self.draw_grid()
        self.comp_job = self.root.after(110, self._step_competition)

    def reset_all(self):
        self.stop_loops()
        self.grid = create_warehouse_grid(self.rows, self.cols)
        self.orders = list(self.default_orders)
        self.comp_orders = list(self.default_orders)
        self.robot_pos = self.station
        self.bot_a_pos = self.station
        self.bot_b_pos = (16, 16)
        self.bot_a_score = 0
        self.bot_b_score = 0
        self.anim_path = []
        self.bot_a_path = []
        self.bot_b_path = []
        self.comparison_var.set("Simple Order Cost: - | Hill Climbing Cost: -")
        self.metrics_var.set("A* Expanded Nodes: - | HC Expanded Nodes: -")
        self.comp_var.set("Robot A: 0 orders | Robot B: 0 orders")
        self.status_var.set("Reset complete. Click any cell to add/remove obstacles.")
        self.draw_grid()

    def draw_grid(self):
        self.canvas.delete("all")
        s = self.cell_size

        for r in range(self.rows):
            for c in range(self.cols):
                x1, y1 = c * s, r * s
                x2, y2 = x1 + s, y1 + s
                fill = "#ffffff" if self.grid[r][c] == 0 else "#334155"
                self.canvas.create_rectangle(x1, y1, x2, y2, fill=fill, outline="#cbd5e1")

        # Highlight remaining path cells for single robot
        for r, c in self.anim_path[self.anim_idx :]:
            self.canvas.create_oval(c * s + 11, r * s + 11, c * s + s - 11, r * s + s - 11, fill="#93c5fd", outline="")

        # Packing station
        sr, sc = self.station
        self.canvas.create_rectangle(sc * s + 3, sr * s + 3, sc * s + s - 3, sr * s + s - 3, fill="#2563eb", outline="white")
        self.canvas.create_text(sc * s + s / 2, sr * s + s / 2, text="S", fill="white", font=("Arial", 9, "bold"))

        # Orders
        active_orders = self.comp_orders if self.comp_active else self.orders
        for idx, (orr, orc) in enumerate(active_orders, start=1):
            self.canvas.create_rectangle(orc * s + 4, orr * s + 4, orc * s + s - 4, orr * s + s - 4, fill="#f97316", outline="white")
            self.canvas.create_text(orc * s + s / 2, orr * s + s / 2, text=str(idx), fill="white", font=("Arial", 8, "bold"))

        if self.comp_active:
            ar, ac = self.bot_a_pos
            br, bc = self.bot_b_pos
            self.canvas.create_oval(ac * s + 4, ar * s + 4, ac * s + s - 4, ar * s + s - 4, fill="#7e22ce", outline="white", width=2)
            self.canvas.create_text(ac * s + s / 2, ar * s + s / 2, text="A", fill="white", font=("Arial", 8, "bold"))

            self.canvas.create_oval(bc * s + 4, br * s + 4, bc * s + s - 4, br * s + s - 4, fill="#0d9488", outline="white", width=2)
            self.canvas.create_text(bc * s + s / 2, br * s + s / 2, text="B", fill="white", font=("Arial", 8, "bold"))
        else:
            rr, rc = self.robot_pos
            self.canvas.create_oval(rc * s + 4, rr * s + 4, rc * s + s - 4, rr * s + s - 4, fill="#16a34a", outline="white", width=2)
            self.canvas.create_text(rc * s + s / 2, rr * s + s / 2, text="R", fill="white", font=("Arial", 8, "bold"))


if __name__ == "__main__":
    root = tk.Tk()
    app = WarehouseApp(root)
    root.mainloop()