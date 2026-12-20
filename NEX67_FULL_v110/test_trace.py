from pathlib import Path
from tempfile import TemporaryDirectory
import json,unittest
from trace_recorder import TraceRecorder
class Tests(unittest.TestCase):
 def test_order_and_close(self):
  with TemporaryDirectory()as tmp:
   t=TraceRecorder(Path(tmp));t.put('serial_rx','TARGET row=3.5 col=3.5 mm=230');t.put('serial_rx','DRIVE | t_ms=100 axis=PAN');t.put('stop_request','网页点击全部停止');t.close();t.close()
   lines=[json.loads(s) for s in t.path.read_text().splitlines()]
   self.assertEqual([s['kind'] for s in lines],['serial_rx','serial_rx','stop_request']);self.assertTrue(all('utc'in s and'monotonic_s'in s for s in lines));self.assertFalse(t.error)
 def test_open_failure(self):
  with TemporaryDirectory()as tmp:
   p=Path(tmp)/'file';p.write_text('x')
   with self.assertRaises(OSError):TraceRecorder(p)
if __name__=='__main__':unittest.main()
