import unittest

from traffic_demand.runtime.traffic_efficiency import TrafficEfficiency


class JunctionQueueTests(unittest.TestCase):
    def test_integrates_only_adjacent_valid_queue_samples(self):
        metric = TrafficEfficiency(approach_ids=['A'])
        for frame, value in ((0, 10), (1, 10), (2, None), (3, 60), (4, 40), (6, 100)):
            approach = dict(approach_id='A', junction_id='J', queue_length_m=value,
                            metric_status='valid' if value is not None else 'invalid')
            metric.update(frame, frame, [], [approach])
        queue = metric.summary([])['queue']['by_junction']['J']
        self.assertEqual(queue['covered_seconds'], 2.)
        self.assertEqual(queue['value'], 30.)
        self.assertEqual(queue['invalid_frames'], 1)
