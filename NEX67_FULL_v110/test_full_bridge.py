import unittest
from unittest.mock import AsyncMock, Mock, patch
import bridge

class FullConsole(unittest.IsolatedAsyncioTestCase):
    async def test_routes_and_interlocks(self):
        port, ble = Mock(), Mock()
        ble.is_connected = True
        ble.write_gatt_char = AsyncMock()
        with patch.object(bridge, 'TraceRecorder'):
            desk = bridge.Desk(port, ble)
        def state(ready=1, motor=0, armed=0, reading=0):
            desk.block_until = 0
            desk.line(f'v110 READY={ready} ON=0 MODE=SOLID RGB=0,0,0 BRIGHT=1 MOTOR={motor} ARMED={armed} COOLING=0 BLE=1')
            desk.line(f'v110 | READING={reading} FOLLOW=0 MODE=DUAL')
        state(0)
        await desk.action('local','take')
        await desk.action('local','ready')
        port.write.assert_called_with(b'P')
        for key, command in bridge.RADIO.items():
            state(armed=int(key=='scan'))
            await desk.action('local',key)
            ble.write_gatt_char.assert_awaited_with(bridge.WRITE,command.encode(),response=True)
        state()
        await desk.action('local','sense')
        port.write.assert_called_with(b'B')
        state(reading=1)
        with self.assertRaises(ValueError):
            await desk.action('local','arm')
        await desk.action('local','follow')
        port.write.assert_called_with(b'F')
        desk.line('HOLD | NO TARGET')
        self.assertIsNone(desk.view('local')['target'])
        desk.line('TARGET row=2.0 col=4.5 mm=195 cells=12 | PAN_OFFSET')
        self.assertEqual(desk.view('local')['target'], (2,4.5,195))
        await desk.action('local','stop')
        port.write.assert_called_with(b'X')
        ble.write_gatt_char.assert_awaited_with(bridge.WRITE,b'STOP',response=True)
