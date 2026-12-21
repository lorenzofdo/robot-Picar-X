import importlib.util
from pathlib import Path
import unittest
def tool():
    spec=importlib.util.spec_from_file_location("ultra",Path("tools/caracterizar_ultrasonido.py"));mod=importlib.util.module_from_spec(spec);spec.loader.exec_module(mod);return mod
class UltrasonicTests(unittest.TestCase):
    def test_groups_invalid_readings(self):
        rows=[{"distance_cm":10,"angle_deg":0,"material":"carton","reading_cm":10},{"distance_cm":10,"angle_deg":0,"material":"carton","reading_cm":None}]
        self.assertEqual(tool().summarise(rows)["cases"]["10cm/0deg/carton"]["invalid_pct"],50.0)
