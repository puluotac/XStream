"""Run offline with python test_link.py. Never connects to a device."""
import unittest
from tempfile import TemporaryDirectory
from pathlib import Path
from xstream_link import execute, pulses


class Stage:
    def __init__(self):
        self.pos = 1000
        self.moved = []
        self.feedback = 1
        self.noise = 0
        self.limit = 0
        self.ready = False
        self.pending = False
        self.drift = 0

    def profile(self, speed):
        return (10, 76229)

    def read(self):
        self.noise = -self.noise
        return self.pos, self.pos * 20 + self.noise + self.drift, [0,0,1,self.limit,0,self.feedback]

    def move(self, speed, delta):
        assert self.ready and not self.pending
        self.pos += delta
        self.moved.append(self.pos)


class Peer:
    def __init__(self, stage, folder):
        self.stage, self.folder = stage, folder
        self.events = []
        self.fault = None

    def guard(self):
        if self.fault == "disconnect" and self.stage.moved:
            raise ConnectionError("lost XStream")

    def send(self, kind, **msg):
        if kind == "BEGIN":
            self.total = 1 if msg["stationary"] else (msg["count"]+1)*msg["passes"]
        elif kind == "READY":
            self.events.append(msg)
            self.stage.pending = True
        else:
            assert kind == "END" and len(self.events) == self.total

    def receive(self, kind, timeout):
        if kind == "ARMED":
            if self.fault == "busy":
                raise RuntimeError("camera busy")
            self.stage.ready = True
            return dict(total=self.total, dir=self.folder, exposureMs=60)
        if kind == "COMPLETE":
            return dict(saved=self.total)
        if self.fault == "timeout":
            raise TimeoutError("no DONE")
        event = self.events[-1].copy()
        self.stage.pending = False
        if self.fault == "mismatch":
            event["seq"] += 1
        if self.fault == "drift":
            self.stage.drift = 4
        fname = self.folder / f"{event['seq']}.tiff"
        if self.fault != "missing":
            fname.write_bytes(b"a" * 220)
        return dict(file=str(fname),**event)


class Tests(unittest.TestCase):
    def setUp(self):
        tmp = TemporaryDirectory()
        self.addCleanup(tmp.cleanup)
        self.s = Stage()
        self.peer = Peer(self.s, Path(tmp.name))
        self.p = dict(count=2,step=.005,start=1.0,fine=True,do_return=True,repeat=False,
                      speed=0,tol=2,settle=.5)

    def run_plan(self, bounds=(1000,1010), **updates):
        execute(self.s,self.peer,dict(self.p,**updates),lambda *a:None,lambda *a:None,
                bounds=bounds, delay=lambda _:None)

    def test_success(self):
        self.run_plan()
        self.assertEqual(self.s.moved, [1005,1004,1005,1010,1009,1010,1000])
        self.assertEqual([m["rdp"] for m in self.peer.events],[1000,1005,1010])

    def test_offset_and_fifty_steps(self):
        self.s.drift=-43
        self.run_plan(bounds=(1000,2300),count=50,step=.026,settle=.2)
        self.assertEqual([m["target"] for m in self.peer.events],list(range(1000,2301,26)))
        self.assertEqual([m["step"] for m in self.peer.events],list(range(51)))
        m=self.peer.events[20]
        self.assertEqual((m["seq"],m["rdp"],m["rde"],m["offsetUm"]),(21,1520,30357,-2.15))
        self.assertEqual(self.s.pos,1000)

    def test_start_elsewhere_reverse(self):
        self.s.drift=58
        self.run_plan(start=1.010,step=-.005,fine=False,do_return=False)
        self.assertEqual(self.s.moved,[1010,1005,1000])
        self.assertEqual([m["rdp"] for m in self.peer.events],[1010,1005,1000])

    def test_repeat(self):
        self.run_plan(fine=False,repeat=True)
        self.assertEqual([m["seq"] for m in self.peer.events],[1,2,3,4,5,6])
        self.assertEqual([m["pass"] for m in self.peer.events],[1,1,1,2,2,2])
        self.assertEqual([m["target"] for m in self.peer.events],[1000,1005,1010]*2)
        self.assertEqual(self.s.pos,1000)

    def test_spot(self):
        self.s.feedback=0
        self.run_plan(stationary=True, count=1, step=0, fine=False, do_return=False)
        self.assertFalse(self.s.moved)
        self.assertEqual(len(self.peer.events),1)

    def test_bounds_and_plan(self):
        for p in [dict(step=.006),dict(step=-.001),dict(step=.0009),dict(expected_start=999),
                  dict(start=1.002),dict(count=0),dict(settle=-1)]:
            with self.assertRaises(RuntimeError):
                self.run_plan(**p)
            self.assertFalse(self.s.moved)
        self.assertEqual(pulses(-.005),-5)

    def test_repeat_at_lower_boundary(self):
        self.run_plan(repeat=True,bounds=(1000,1010))
        self.assertEqual([m["target"] for m in self.peer.events],[1000,1005,1010]*2)
        self.assertTrue(all(1000<=n<=1010 for n in self.s.moved))

    def test_before_camera(self):
        self.peer.fault="busy"
        with self.assertRaises(RuntimeError):
            self.run_plan()
        self.assertFalse(self.s.moved)

    def test_disconnect(self):
        self.peer.fault="disconnect"
        with self.assertRaises(ConnectionError):
            self.run_plan()
        self.assertEqual(self.s.moved,[1005])
        self.assertEqual([m["target"] for m in self.peer.events],[1000])

    def test_limit(self):
        self.s.limit=1
        with self.assertRaises(RuntimeError):
            self.run_plan()
        self.assertFalse(self.s.moved)

    def test_feedback(self):
        self.s.feedback=0
        with self.assertRaises(RuntimeError):
            self.run_plan()
        self.assertEqual([m["target"] for m in self.peer.events],[1000])
        self.assertEqual(self.s.moved,[1005])

    def test_failed_positioning_to_start(self):
        self.s.feedback=0
        with self.assertRaises(RuntimeError):
            self.run_plan(start=1.001, count=1)
        self.assertFalse(self.peer.events)
        self.assertEqual(self.s.moved,[1001])

    def test_unstable(self):
        self.s.noise=2
        with self.assertRaises(RuntimeError):
            self.run_plan()
        self.assertFalse(self.peer.events)

    def test_missing_bad_or_lost_done(self):
        for fault in ["missing","mismatch","timeout","drift"]:
            self.s=Stage()
            self.peer=Peer(self.s,self.peer.folder)
            self.peer.fault=fault
            with self.assertRaises((RuntimeError,TimeoutError)):
                self.run_plan()
            self.assertFalse(self.s.moved)
            self.assertEqual(len(self.peer.events),1)


if __name__ == "__main__":
    unittest.main(verbosity=2)
