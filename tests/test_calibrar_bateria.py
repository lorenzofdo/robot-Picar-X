import importlib.util
from pathlib import Path
import unittest
def tool():
    spec=importlib.util.spec_from_file_location("battery_cal",Path("tools/calibrar_bateria.py"));mod=importlib.util.module_from_spec(spec);spec.loader.exec_module(mod);return mod
class BatteryCalibrationTests(unittest.TestCase):
    def test_calculates_manual_offset(self):
        result=tool().summarise([{ "hat_v":7.0,"multimeter_v":7.2},{"hat_v":6.8,"multimeter_v":7.0}]);self.assertEqual(result["offset_adc_v"],.2)
