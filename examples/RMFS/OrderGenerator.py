"""Emit the initial RMFS order batch and subsequent arrivals."""

from math import inf
from random import Random

from socs.devs import DEVS
from socs.devs.TESBase import PortValue


class OrderGenerator(DEVS):
    def __init__(self, order_count=100, *, initial_orders=None, arrival_pattern='fixed',
                 arrival_interval=10., arrival_seed=0):
        super().__init__("OrderGenerator")
        if not isinstance(order_count, int) or isinstance(order_count, bool) or order_count < 0:
            raise ValueError("order_count must be a nonnegative integer")
        self.order_count = order_count
        self.initial_orders = order_count if initial_orders is None else initial_orders
        if type(self.initial_orders) is not int or not 0 <= self.initial_orders <= order_count:
            raise ValueError("Initial orders must be between zero and total orders.")
        if arrival_pattern not in ('fixed', 'random'):
            raise ValueError("Unknown order arrival pattern.")
        if type(arrival_interval) not in (int, float) or not 0.1 <= arrival_interval <= 3600.:
            raise ValueError("Order arrival interval must be between 0.1 and 3,600 seconds.")
        if type(arrival_seed) is not int or not 0 <= arrival_seed <= 2147483647:
            raise ValueError("Arrival seed must be an integer from 0 to 2,147,483,647.")
        rng = Random(arrival_seed)
        self.intervals = tuple(
            arrival_interval if arrival_pattern == 'fixed' else rng.expovariate(1 / arrival_interval)
            for _ in range(order_count - self.initial_orders)
        )
        self.add_output_ports("!orders")

    def set_initial_state(self):
        self.sent = 0

    def tau(self):
        if self.sent >= self.order_count:
            return inf
        if self.sent < self.initial_orders:
            return 0
        return self.intervals[self.sent - self.initial_orders]

    def delta_x(self, event):
        return False

    def delta_y(self):
        first = self.sent + 1
        self.sent = max(self.initial_orders, first)
        return PortValue("!orders", tuple(range(first, self.sent + 1)))

    def get_state(self):
        return self.sent

    def set_state(self, state):
        self.sent = self.order_count if state is True else int(state)
