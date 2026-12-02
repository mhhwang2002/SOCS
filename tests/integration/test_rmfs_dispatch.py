import unittest

from examples.RMFS.dispatch import match_layers
from examples.RMFS.OrderGenerator import OrderGenerator


class RMFSDispatchTest(unittest.TestCase):
    def test_matching_reassigns_first_order_to_start_both(self):
        matches = match_layers((1, 2), (
            [(1, 'A', 0), (1, 'B', 0), (2, 'A', 0)],
            [('A', 'R1', 1), ('A', 'R2', 3), ('B', 'R1', 2)],
        ))
        self.assertEqual(matches, [(1, 'B', 'R1'), (2, 'A', 'R2')])

    def test_fifo_order_cannot_be_skipped(self):
        matches = match_layers((1, 2, 3), (
            [(1, 'A', 0), (2, 'A', 0), (3, 'B', 0)],
            [('A', 'R1', 1), ('B', 'R2', 1)],
        ))
        self.assertEqual(matches, [(1, 'A', 'R1')])

    def test_batch_workstations_minimize_total_cost(self):
        matches = match_layers(('R1', 'R2'), (
            [('R1', 1, 5), ('R1', 2, 7), ('R2', 1, 6), ('R2', 2, 20)],
        ), strict_prefix=False)
        self.assertEqual(matches, [('R1', 2), ('R2', 1)])

    def test_fixed_arrivals_emit_batch_then_single_orders(self):
        generator = OrderGenerator(4, initial_orders=2, arrival_interval=7)
        generator.set_initial_state()
        observed = [(generator.tau(), generator.delta_y().value) for _ in range(3)]
        self.assertEqual(observed, [(0, (1, 2)), (7, (3,)), (7, (4,))])
        self.assertEqual(generator.tau(), float('inf'))

    def test_seeded_arrivals_replay_after_restoring_state(self):
        generator = OrderGenerator(3, initial_orders=0, arrival_pattern='random', arrival_seed=9)
        generator.set_initial_state()
        self.assertGreater(generator.tau(), 0)
        self.assertEqual(generator.delta_y().value, (1,))
        state = generator.get_state()
        expected = generator.tau(), generator.delta_y().value
        generator.set_state(state)
        self.assertEqual((generator.tau(), generator.delta_y().value), expected)
