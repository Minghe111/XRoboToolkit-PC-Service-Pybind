import unittest

from check_body_stream import compare


def sample(n, **changes):
    data = dict(json_seq=n, head_seq=n, body_present=n, joint_arrays=n,
                parse_error_count=0, disconnect_count=0, stamps=(n,) * 24,
                server_online=True, device_online=True)
    data.update(changes)
    return data


class BodyStreamTest(unittest.TestCase):
    def test_disconnect_and_reset_block_cross_session_deltas(self):
        for current in (sample(4, disconnect_count=1), sample(0)):
            self.assertEqual(compare(sample(1), current), {"status": "new baseline needed"})
        self.assertEqual(compare(sample(1), sample(2, device_online=False)), {"status": "offline"})

    def test_distinguish_transport_body_and_joints(self):
        start = sample(1)
        for end, expected in [(sample(1), "no state callbacks"),
                              (sample(2, body_present=1, joint_arrays=1), "no Body sections"),
                              (sample(2, joint_arrays=1), "no joints arrays")]:
            self.assertEqual(compare(start, end)["status"], expected)

    def test_empty_or_partial_updates(self):
        frozen = compare(sample(1), sample(2, stamps=(1,) * 24))
        self.assertEqual(frozen["unchanged"], 24)
        mixed = compare(sample(1), sample(2, stamps=(1, 0) + (2,) * 22, parse_error_count=3))
        self.assertEqual((mixed["advancing"], mixed["regressed"], mixed["unchanged"]), (22, 1, 1))
        self.assertEqual(mixed["parse_error_count"], 3)
        self.assertEqual(mixed["status"], "joint clock moved backwards")

    def test_wrong_width(self):
        with self.assertRaises(ValueError):
            compare(sample(0), sample(1, stamps=()))


if __name__ == "__main__":
    unittest.main()
