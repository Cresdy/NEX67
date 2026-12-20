import unittest
from decode_depth import decode


class DepthRecords(unittest.TestCase):
    def test_roundtrip_with_interleaved_status_and_missing_half(self):
        def part(seq, index):
            data = ''.join(f'{i:04x}' for i in range(index*32, index*32+32))
            return dict(kind='serial_rx', line=f'DEPTH8 {seq} 220 {index} 1 POST_MOTION_JUMP {data}')
        rows = [part(7,0), part(8,1), part(9,0), dict(kind='serial_rx',line='STOP ALL'), part(9,1)]
        frames = list(decode(rows))
        self.assertEqual(len(frames), 1)
        self.assertEqual(frames[0]['seq'], 9)
        self.assertEqual(frames[0]['mm'], [list(range(i,i+8)) for i in range(0,64,8)])
