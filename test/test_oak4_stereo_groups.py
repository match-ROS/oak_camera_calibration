"""Exercise the Stereo HDR queue without opening a camera."""
from datetime import timedelta
from pathlib import Path
import sys
import unittest
from unittest.mock import Mock, patch

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / 'tools'))
from oak4_depth_capture import stereo_groups


def group(times, sequences):
    frames = [Mock(getTimestampDevice=Mock(return_value=timedelta(seconds=timestamp)),
                   getSequenceNum=Mock(return_value=sequence))
              for timestamp, sequence in zip(times, sequences, strict=True)]
    return dict(zip(('left', 'right', 'depth'), frames, strict=True))


class StereoGroupTests(unittest.TestCase):
    def setUp(self):
        self.rejected = dict(count=0, last=None)

    def test_mismatched_group_is_skipped_and_fresh_match_is_used(self):
        mismatch = group([1.000, 1.001, 1.001], [8, 8, 7])
        depth_lag = group([1.100, 1.101, 1.104], [9, 9, 9])
        left_lag = group([1.188, 1.201, 1.201], [10, 10, 10])
        match = group([1.301, 1.302, 1.302], [11, 11, 11])
        queue = Mock(tryGet=Mock(side_effect=[mismatch, depth_lag, left_lag, match]))

        sample = next(stereo_groups(queue, 6, self.rejected))

        self.assertEqual(sample, tuple(match.values()))
        self.assertEqual(self.rejected, dict(count=3, last=dict(
            timestamp_device_s=[1.188, 1.201, 1.201], sequences=[10, 10, 10])))

    def test_mismatched_groups_do_not_extend_the_deadline(self):
        mismatch = group([1.000, 1.001, 1.001], [8, 8, 7])
        queue = Mock(tryGet=Mock(return_value=mismatch))
        with patch('oak4_depth_capture.time.monotonic', side_effect=[0, 1, 5, 6]):
            self.assertEqual(list(stereo_groups(queue, 6, self.rejected)), [])

        self.assertEqual(self.rejected['count'], 2)
        self.assertEqual(queue.tryGet.call_count, 2)
