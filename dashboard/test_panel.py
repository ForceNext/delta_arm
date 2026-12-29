"""Run with python3 -m unittest discover dashboard. Does not connect to motors."""
import io
import json
import unittest
from unittest.mock import patch
import server


class TestPanel(unittest.TestCase):
    def setUp(self):
        self.t = 1000.
        timer = patch.object(server, 'clock', lambda: self.t)
        timer.start()
        self.addCleanup(timer.stop)
        self.panel = server.Panel(False)
        self.panel.tick(self.t)
        self.token = self.panel.action(dict(op='arm'))['token']

    def action(self, op, **kwargs):
        return self.panel.action(dict(op=op, token=self.token, **kwargs))

    def advance(self, ticks):
        for _ in range(ticks):
            self.t += .011
            self.panel.tick(self.t)

    def test_jog_release_and_order(self):
        self.action('move', jog=[0,1], speed=10, order=1, hold='a')
        self.advance(10)
        self.action('release', order=3)
        self.advance(4)
        self.assertAlmostEqual(self.panel.xy[0], 1.1, places=3)
        self.assertEqual(self.panel.mode, 0)
        with self.assertRaises(ValueError):
            self.action('move', jog=[0,1], speed=10, order=2, hold='b')

    def test_heartbeat_and_lock(self):
        self.action('move', goal=[25,0,250], speed=15, order=1, hold='a')
        for i in range(5):
            self.advance(9)
            self.action('ping',hold='a')
        self.assertTrue(self.panel.motion)
        self.advance(31)
        self.assertIsNone(self.panel.owner)
        self.assertEqual(self.panel.mode, 0)

    def test_bounds(self):
        for i, goal in enumerate(([0,0,310],[151,0,250],[130,0,180],[0,float('nan'),250])):
            with self.assertRaises(ValueError):
                self.action('move',goal=goal,speed=10,order=i+1,hold='a')
        self.assertIsNone(self.panel.motion)

    def test_other_writer(self):
        self.panel.link = link = unittest.mock.Mock()
        data = server.shm.ArmSharedData()
        data.command.magic = server.shm.ARM_SHM_MAGIC
        data.command.seq = 88
        data.command.mode = 1
        link.snapshot.return_value = data
        self.action('move',jog=[1,1],speed=5,order=1,hold='a')
        self.advance(1)
        self.assertIsNone(self.panel.owner)
        link.write.assert_not_called()

    def test_http(self):
        # Drive the actual handler through file-like streams without binding a port.
        class Request:
            def makefile(self,*_):
                return io.BytesIO(self.data)
            def sendall(self,data):
                self.response += data
        def call(path, op=None, origin='http://127.0.0.1:8765'):
            req = Request()
            req.response = b''
            body = json.dumps(op) if op else ''
            req.data = (f'{"POST" if op else "GET"} {path} HTTP/1.0\r\nHost: 127.0.0.1:8765\r\n'
                        f'Origin: {origin}\r\nContent-Type: application/json\r\n'
                        f'Content-Length: {len(body)}\r\n\r\n{body}').encode()
            server.Handler(req,('127.0.0.1',1),None)
            return req.response
        with patch.multiple(server,create=True,address='127.0.0.1:8765',panel=self.panel):
            for path in ['/','/ui.js','/ui.css','/state']:
                self.assertIn(b'200 OK',call(path))
            self.assertIn(b'403',call('/control',dict(op='stop'),'https://invalid.example'))
            self.assertIn(b'200 OK',call('/control',dict(op='stop')))
            self.assertIsNone(self.panel.owner)
