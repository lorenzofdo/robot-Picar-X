import unittest

from robotica.stall_detector import StallDetector


class FakeClock:
    def __init__(self) -> None:
        self.now = 0.0

    def __call__(self) -> float:
        return self.now


def make(clock: FakeClock) -> StallDetector:
    return StallDetector(window_s=2.0, min_change_cm=3.0, max_range_cm=150.0, monotonic=clock)


class StallDetectorTests(unittest.TestCase):
    def test_constant_distance_while_driving_is_stall(self):
        clock = FakeClock()
        d = make(clock)
        self.assertFalse(d.update(driving=True, distance_cm=100.0))
        clock.now = 1.9
        self.assertFalse(d.update(driving=True, distance_cm=100.5))
        clock.now = 2.0
        self.assertTrue(d.update(driving=True, distance_cm=100.0))

    def test_changing_distance_is_not_stall(self):
        clock = FakeClock()
        d = make(clock)
        for i, distance in enumerate([100.0, 95.0, 90.0, 85.0, 80.0]):
            clock.now = i * 1.5
            self.assertFalse(d.update(driving=True, distance_cm=distance))

    def test_not_driving_resets(self):
        clock = FakeClock()
        d = make(clock)
        d.update(driving=True, distance_cm=100.0)
        clock.now = 1.5
        d.update(driving=False, distance_cm=100.0)
        clock.now = 3.0
        self.assertFalse(d.update(driving=True, distance_cm=100.0))

    def test_out_of_range_is_not_evidence(self):
        clock = FakeClock()
        d = make(clock)
        for i in range(5):
            clock.now = i * 1.0
            self.assertFalse(d.update(driving=True, distance_cm=300.0))

    def test_invalid_reading_is_not_evidence(self):
        clock = FakeClock()
        d = make(clock)
        d.update(driving=True, distance_cm=100.0)
        clock.now = 3.0
        self.assertFalse(d.update(driving=True, distance_cm=None))
        self.assertFalse(d.update(driving=True, distance_cm=float("nan")))

    def test_invalid_config_raises(self):
        with self.assertRaises(ValueError):
            StallDetector(window_s=0, min_change_cm=3.0, max_range_cm=150.0)
        with self.assertRaises(ValueError):
            StallDetector(window_s=2.0, min_change_cm=float("inf"), max_range_cm=150.0)



class StallRobustnessTests(unittest.TestCase):
    def test_noise_of_one_cm_does_not_hide_a_stall_with_median(self):
        clock = FakeClock()
        d = StallDetector(window_s=2.0, min_change_cm=3.0, max_range_cm=150.0, median_n=3, monotonic=clock)
        noisy = [100.0, 102.0, 99.0, 101.5, 98.5, 100.5, 102.5, 99.0, 101.0, 100.0, 99.5, 101.0]
        hits = []
        for i, value in enumerate(noisy * 2):
            clock.now = i * 0.1
            hits.append(d.update(driving=True, distance_cm=value))
        self.assertTrue(any(hits))

    def test_single_spike_does_not_reset_the_window_with_median(self):
        clock = FakeClock()
        d = StallDetector(window_s=1.0, min_change_cm=3.0, max_range_cm=150.0, median_n=3, monotonic=clock)
        values = [100.0] * 6 + [140.0] + [100.0] * 8
        hits = []
        for i, value in enumerate(values):
            clock.now = i * 0.1
            hits.append(d.update(driving=True, distance_cm=value))
        self.assertTrue(hits[-1])

    def test_grace_after_start_driving(self):
        clock = FakeClock()
        d = StallDetector(window_s=1.0, min_change_cm=3.0, max_range_cm=150.0, grace_s=1.0, monotonic=clock)
        hits = []
        for i in range(25):  # 2,4 s quieto mandando avanzar
            clock.now = i * 0.1
            hits.append(d.update(driving=True, distance_cm=100.0))
        self.assertFalse(any(hits[:20]))  # gracia 1 s + ventana 1 s
        self.assertTrue(hits[-1])

    def test_stop_driving_restarts_grace(self):
        clock = FakeClock()
        d = StallDetector(window_s=1.0, min_change_cm=3.0, max_range_cm=150.0, grace_s=1.0, monotonic=clock)
        for i in range(15):
            clock.now = i * 0.1
            d.update(driving=True, distance_cm=100.0)
        clock.now = 1.6
        self.assertFalse(d.update(driving=False, distance_cm=100.0))
        clock.now = 1.7
        self.assertFalse(d.update(driving=True, distance_cm=100.0))
        clock.now = 3.0
        self.assertFalse(d.update(driving=True, distance_cm=100.0))  # aún en gracia + ventana

    def test_isolated_missing_echo_does_not_reset_the_window(self):
        clock = FakeClock()
        d = StallDetector(window_s=1.0, min_change_cm=3.0, max_range_cm=150.0, max_gap_s=0.6, monotonic=clock)
        hits = []
        for i in range(30):  # un -1 (None) cada 0,4 s, como en modo línea
            clock.now = i * 0.1
            hits.append(d.update(driving=True, distance_cm=None if i % 4 == 3 else 100.0))
        self.assertTrue(any(hits))

    def test_long_gap_without_echo_resets(self):
        clock = FakeClock()
        d = StallDetector(window_s=1.0, min_change_cm=3.0, max_range_cm=150.0, max_gap_s=0.6, monotonic=clock)
        d.update(driving=True, distance_cm=100.0)
        for i in range(1, 9):
            clock.now = i * 0.1
            d.update(driving=True, distance_cm=None)
        clock.now = 1.0
        self.assertFalse(d.update(driving=True, distance_cm=100.0))  # nueva referencia

    def test_bad_median_or_grace_rejected(self):
        for kwargs in ({"median_n": 0}, {"median_n": 2}, {"grace_s": -1.0}, {"grace_s": float("nan")},
                       {"max_gap_s": -0.1}, {"max_gap_s": float("inf")}):
            with self.subTest(kwargs=kwargs):
                with self.assertRaises(ValueError):
                    StallDetector(window_s=1.0, min_change_cm=3.0, max_range_cm=150.0, **kwargs)


if __name__ == "__main__":
    unittest.main()
