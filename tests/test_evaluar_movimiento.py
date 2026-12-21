import base64, importlib.util, json
from pathlib import Path
from tempfile import TemporaryDirectory
import unittest

def tool():
    spec=importlib.util.spec_from_file_location("motion_eval", Path("tools/evaluar_movimiento.py")); mod=importlib.util.module_from_spec(spec); spec.loader.exec_module(mod); return mod
def write(path, rgb): path.write_text(json.dumps({"width":16,"height":16,"rgb":base64.b64encode(rgb).decode()}))
class MotionEvaluationTests(unittest.TestCase):
    def test_counts_static_pair(self):
        with TemporaryDirectory() as directory:
            a,b=Path(directory)/"a.json",Path(directory)/"b.json"; rgb=bytes([20,20,20])*256; write(a,rgb); write(b,rgb)
            result=tool().evaluate([{ "before":str(a),"after":str(b),"moving":False}]); self.assertEqual(result["aciertos"],1)
