from collections import deque
from threading import Lock
from typing import Deque, Dict, List

import matplotlib.pyplot as plt
from matplotlib.animation import FuncAnimation


class SentryStatePanel:
    def __init__(self, history_sec: float = 60.0) -> None:
        self.history_sec = history_sec
        self.lock = Lock()
        self.state_line_offset = 0.03
        self.cost_line_offset = 0.05

        self.times: Deque[float] = deque()
        self.state_now: Deque[float] = deque()
        self.request_state: Deque[float] = deque()
        self.best_action: Deque[float] = deque()

        self.cost_1: Deque[float] = deque()
        self.cost_2: Deque[float] = deque()
        self.cost_3: Deque[float] = deque()

        self.game_progress: int = 0

        self.fig, (self.ax_top, self.ax_bottom) = plt.subplots(2, 1, sharex=True, figsize=(12, 8))
        self.fig.canvas.manager.set_window_title("Sentry State Panel")

        self.ax_top.set_title("State Curves")
        self.ax_top.set_ylabel("State (1/2/3)")
        self.ax_top.set_ylim(0.5, 3.5)
        self.ax_top.set_yticks([1.0, 2.0, 3.0])
        self.ax_top.grid(True, alpha=0.3)

        self.ax_bottom.set_title("Action Costs")
        self.ax_bottom.set_ylabel("Cost")
        self.ax_bottom.set_xlabel("Time (s)")
        self.ax_bottom.grid(True, alpha=0.3)

        (self.line_state_now,) = self.ax_top.plot([], [], color="#d62728", linewidth=1.8, label="/referee state_now")
        (self.line_request_state,) = self.ax_top.plot([], [], color="#1f77b4", linewidth=1.8, label="/serial/request_state_change")
        (self.line_best_action,) = self.ax_top.plot([], [], color="#2ca02c", linewidth=1.8, label="sentry_mpc best_action")

        (self.line_cost_1,) = self.ax_bottom.plot([], [], color="#d62728", linewidth=1.8, label="action1 cost")
        (self.line_cost_2,) = self.ax_bottom.plot([], [], color="#1f77b4", linewidth=1.8, label="action2 cost")
        (self.line_cost_3,) = self.ax_bottom.plot([], [], color="#2ca02c", linewidth=1.8, label="action3 cost")

        self.ax_top.legend(loc="upper left")
        self.ax_bottom.legend(loc="upper left")

        self.game_text_top = self.ax_top.text(
            0.5,
            1.03,
            "game_progress: 0",
            transform=self.ax_top.transAxes,
            ha="center",
            va="bottom",
            fontsize=11,
            fontweight="bold",
        )
        self.game_text_bottom = self.ax_bottom.text(
            0.5,
            1.03,
            "game_progress: 0",
            transform=self.ax_bottom.transAxes,
            ha="center",
            va="bottom",
            fontsize=11,
            fontweight="bold",
        )

        self.animation = FuncAnimation(self.fig, self._update_plot, interval=200, blit=False)

    def update_game_progress(self, game_progress: int) -> None:
        with self.lock:
            self.game_progress = int(game_progress)

    def add_state_sample(
        self,
        t_sec: float,
        referee_state_now: int,
        request_state_change: int,
        best_action: int,
    ) -> None:
        with self.lock:
            self.times.append(t_sec)
            self.state_now.append(float(referee_state_now))
            self.request_state.append(float(request_state_change))
            self.best_action.append(float(best_action))

            self._trim_history_locked()

    def add_cost_sample(self, action_costs: Dict[int, float]) -> None:
        with self.lock:
            if not self.times:
                return
            self.cost_1.append(float(action_costs.get(1, 0.0)))
            self.cost_2.append(float(action_costs.get(2, 0.0)))
            self.cost_3.append(float(action_costs.get(3, 0.0)))
            self._sync_cost_length_locked()

    def show(self) -> None:
        plt.tight_layout()
        plt.show()

    def _trim_history_locked(self) -> None:
        if not self.times:
            return
        now = self.times[-1]
        while self.times and (now - self.times[0]) > self.history_sec:
            self.times.popleft()
            self.state_now.popleft()
            self.request_state.popleft()
            self.best_action.popleft()
            if self.cost_1:
                self.cost_1.popleft()
            if self.cost_2:
                self.cost_2.popleft()
            if self.cost_3:
                self.cost_3.popleft()

    def _sync_cost_length_locked(self) -> None:
        target_len = len(self.times)
        while len(self.cost_1) > target_len:
            self.cost_1.popleft()
        while len(self.cost_2) > target_len:
            self.cost_2.popleft()
        while len(self.cost_3) > target_len:
            self.cost_3.popleft()
        while len(self.cost_1) < target_len:
            self.cost_1.append(0.0)
        while len(self.cost_2) < target_len:
            self.cost_2.append(0.0)
        while len(self.cost_3) < target_len:
            self.cost_3.append(0.0)

    def _update_plot(self, _frame: int) -> List:
        with self.lock:
            x = list(self.times)
            y_state_now = list(self.state_now)
            y_request = list(self.request_state)
            y_best = list(self.best_action)
            y_cost_1 = list(self.cost_1)
            y_cost_2 = list(self.cost_2)
            y_cost_3 = list(self.cost_3)
            game_progress = self.game_progress

        if x:
            x0 = x[0]
            x = [v - x0 for v in x]

        y_request_plot = [v - self.state_line_offset for v in y_request]
        y_best_plot = [v + self.state_line_offset for v in y_best]

        y_cost_1_plot = [v - self.cost_line_offset for v in y_cost_1]
        y_cost_2_plot = y_cost_2
        y_cost_3_plot = [v + self.cost_line_offset for v in y_cost_3]

        self.line_state_now.set_data(x, y_state_now)
        self.line_request_state.set_data(x, y_request_plot)
        self.line_best_action.set_data(x, y_best_plot)

        self.line_cost_1.set_data(x, y_cost_1_plot)
        self.line_cost_2.set_data(x, y_cost_2_plot)
        self.line_cost_3.set_data(x, y_cost_3_plot)

        if x:
            self.ax_top.set_xlim(max(0.0, x[-1] - self.history_sec), x[-1] + 0.5)
            all_costs = y_cost_1_plot + y_cost_2_plot + y_cost_3_plot
            max_cost = max(all_costs) if all_costs else 1.0
            min_cost = min(all_costs) if all_costs else 0.0
            pad = max(0.5, 0.1 * (max_cost - min_cost + 1.0))
            self.ax_bottom.set_ylim(max(0.0, min_cost - pad), max_cost + pad)

        game_text = f"game_progress: {game_progress}"
        self.game_text_top.set_text(game_text)
        self.game_text_bottom.set_text(game_text)

        return [
            self.line_state_now,
            self.line_request_state,
            self.line_best_action,
            self.line_cost_1,
            self.line_cost_2,
            self.line_cost_3,
            self.game_text_top,
            self.game_text_bottom,
        ]
