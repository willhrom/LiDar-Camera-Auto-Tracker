import hashlib
import io
import json
import math
import os
import re
import socket
import tempfile
import threading
import time
import unittest
import urllib.error
import urllib.request
from http.server import BaseHTTPRequestHandler, HTTPServer, ThreadingHTTPServer
from unittest import mock
from urllib.parse import parse_qs, urlsplit

import numpy as np

import aim
import camera
import lidar
import main
import net
import outline
import phone
import practice
import share
import stage
import tracker
import updates


class FakeUE150(BaseHTTPRequestHandler):
    """Answers the way Panasonic's interface specification says."""
    asked, standby, slow, short = [], False, 0, False
    sim = None

    def log_message(self, *_):
        pass

    def do_GET(self):
        time.sleep(self.slow)
        parts = urlsplit(self.path)
        c = parse_qs(parts.query)["cmd"][0]
        self.asked.append((time.monotonic(), c))
        if parts.path != "/cgi-bin/aw_ptz":
            text = "eR1"
        elif self.standby:
            text = "eR2:" + c[1:4]
        elif c == "#APC":
            p, t = self.sim.read()
            text = f"aPC{round(p * camera.UNITS) + 0x8000:04X}{0x8000 - round(t * camera.UNITS):04X}"
        elif c == "#PTV" and not self.short:
            p, t = self.sim.read()
            text = f"pTV{round(p * camera.UNITS) + 0x8000:04X}{0x8000 - round(t * camera.UNITS):04X}800555FFF"
        elif m := re.fullmatch(r"#PTS(\d\d)(\d\d)", c):
            self.sim.drive(int(m[1]) - 50, int(m[2]) - 50)
            text = "pTS" + m[1] + m[2]
        elif m := re.fullmatch(r"#Z(\d\d)", c):
            self.sim.pull(int(m[1]) - 50)
            text = "zS" + m[1]
        else:
            text = "eR1:" + c[1:]
        body = text.encode()
        self.send_response(200)
        self.send_header("Content-Length", str(len(body)))
        self.end_headers()
        self.wfile.write(body)


def fake(sim=None, **traits):
    """A camera of its own: (server, handler)."""
    kind = type("Fake", (FakeUE150,), {"asked": [], "sim": sim or camera.PracticeCamera(), **traits})
    server = ThreadingHTTPServer(("127.0.0.1", 0), kind)
    server.daemon_threads = True
    server.handle_error = lambda *_: None            # we hang up on slow ones
    threading.Thread(target=server.serve_forever, daemon=True).start()
    return server, kind


class RigTest(unittest.TestCase):
    """Several cameras."""
    def setUp(self):
        self.show = stage.Stage(remember=False)
        self.addCleanup(self.show.close)

    def camera(self, **traits):
        server, kind = fake(**traits)
        self.addCleanup(server.server_close)
        self.addCleanup(server.shutdown)
        return server, kind, f"127.0.0.1:{server.server_port}"

    # What these wait for only watches. Asking the camera would keep it from answering the app.
    def until(self, test, seconds=30):
        end = time.monotonic() + seconds
        while not test() and time.monotonic() < end:
            time.sleep(0.02)
        self.assertTrue(test())

    def ready(self, count):
        """This many cameras, lined up, and someone standing on the stage."""
        kinds = []
        self.show.lidar = mock.Mock(status="scanning")
        self.show.tracker.background = tracker.Background([9.0] * 720)
        self.speaker = mock.Mock(
            spot=np.array([2.0, 3.0]), pace=np.zeros(2), armed=0.0, slowing=0.0, last=time.monotonic() + 99, when=time.monotonic())
        patch = mock.patch.object(tracker.Tracker, "followed", self.speaker)
        patch.start()
        self.addCleanup(patch.stop)
        for k in range(count):
            if k:
                self.show.add_camera()
            place = camera.PLACES[k]
            server, kind, host = self.camera(sim=camera.PracticeCamera(k))
            kinds.append(kind)
            self.show.connect_camera(host, cam=k)
            r = self.show.rigs[k]
            for spot in ((-3, 1), (3, 1), (3, 4.5), (-3, 4.5)):
                kind.sim.frame(spot)
                r.spots.append((*spot, *kind.sim.read()))
            r._solve()
            self.assertLess(r.aim.error, 0.5, place)
        return kinds

    def test_each_finds_the_speaker_from_where_it_stands(self):
        kinds = self.ready(4)
        self.show.start()
        self.assertTrue(all(r.following for r in self.show.rigs))
        for kind, r in zip(kinds, self.show.rigs):
            want = r.aim.angles(np.array([2.0, 3.0]))
            self.until(lambda: abs(kind.sim.at[0] - want[0]) < 3)
        self.assertGreater(np.ptp([k.sim.read()[0] for k in kinds]), 20)     # really four different places

    def test_one_that_fails_or_holds_leaves_the_others_alone(self):
        kinds = self.ready(3)
        self.show.start()
        third, aims = kinds[2], self.show.rigs[2].aim

        def there(*spot):
            return abs(third.sim.at[0] - aims.angles(np.array(spot))[0]) < 3      # they are 16 apart

        self.until(lambda: there(2.0, 3.0))
        kinds[0].slow = 5                            # hangs
        self.show.hold(1)
        self.assertEqual([r.following for r in self.show.rigs], [True, False, True])
        self.assertFalse(there(-2.5, 2.0))
        self.speaker.spot = np.array([-2.5, 2.0])    # it has a real way to go now
        self.until(lambda: there(-2.5, 2.0))
        self.show.hold()
        self.assertFalse(self.show.following)
        kinds[0].slow = 0

    def test_follow_all_skips_what_is_not_ready(self):
        with self.assertRaisesRegex(stage.UserError, "lidar"):
            self.show.start()
        self.ready(1)
        self.show.add_camera()
        self.show.start()
        self.assertEqual([r.following for r in self.show.rigs], [True, False])
        with self.assertRaises(stage.UserError):
            self.show.start(1)
        with self.assertRaises(stage.UserError):
            self.show.remove_camera(0)               # not while it follows
        with self.assertRaises(stage.UserError):
            self.show.move(1, 1, cam=7)

    def test_arrows_shift_the_shot_while_it_follows(self):
        kind, = self.ready(1)
        r = self.show.rigs[0]
        self.show.start()
        want = r.aim.angles(np.array([2.0, 3.0]))[0]
        self.until(lambda: abs(kind.sim.at[0] - want) < 0.5)
        end = time.monotonic() + 10
        while r.trim[0] < 2 and time.monotonic() < end:
            self.show.move(22, 0)
            time.sleep(0.1)
        self.show.move(0, 0)
        self.assertTrue(r.following)                 # it doesn't let go
        self.assertGreater(r.trim[0], 2)
        self.until(lambda: abs(kind.sim.at[0] - want - r.trim[0]) < 0.5)
        self.assertEqual(r.saved()["trim"], r.trim)
        self.show.center()
        self.until(lambda: abs(kind.sim.at[0] - want) < 0.5)

    def test_a_shift_goes_the_way_of_the_arrow(self):
        for upside_down in (1, -1):                  # some turn the other way
            self.show.rigs[0].speeds.sign = [upside_down] * 2
            for way in ((22, 0), (-22, 0), (0, 22), (0, -22)):
                r = self.show.rigs[0]
                r.trim, r.nudge = [0.0, 0.0], way
                r._shift(0.1)
                self.assertEqual([np.sign(v) for v in r.trim], [np.sign(v) * upside_down for v in way])

    def test_each_has_its_own_address_and_shot(self):
        _, _, host = self.camera()
        self.show.connect_camera(host)
        self.show.add_camera()
        with self.assertRaisesRegex(stage.UserError, "already"):
            self.show.connect_camera(host, cam=1)
        self.show.feel(slack=1.0, cam=1)
        self.assertNotEqual(self.show.rigs[0].operator.slack, 1.0)
        for _ in range(2):
            self.show.add_camera()
        with self.assertRaises(stage.UserError):
            self.show.add_camera()
        self.assertEqual(len({r.name for r in self.show.rigs}), 4)

    def test_works_with_models_that_know_fewer_commands(self):
        _, kind, host = self.camera(short=True)
        box = camera.Camera(host)
        kind.sim.frame((3.0, 2.0))
        for _ in range(3):
            np.testing.assert_allclose(box.read(), kind.sim.read(), atol=0.02)
        self.assertEqual([c for _, c in kind.asked], ["#PTV", "#APC", "#APC", "#APC"])

    def test_remembers_them_all_and_the_one_from_before(self):
        _, _, host = self.camera()
        with tempfile.TemporaryDirectory() as box, mock.patch.object(stage, "folder", lambda: box):
            old = {"zone": stage.START, "ignore": [], "host": host, "login": ["me", "pw"], "spots": [[1, 2, 3, 4]],
                   "speeds": camera.Speeds().save(), "aim": None, "feel": [0.2, 0.4, 0.0],
                   "networks": {"camera": "en7", "lidar": "", "phone": ""}, "source": "", "sharing": False}
            with open(os.path.join(box, "stage.json"), "w", encoding="utf-8") as f:
                json.dump(old, f)
            s = stage.Stage()
            r = s.rigs[0]
            self.assertEqual((r.name, r.host, r.login, r.network, r.spots, r.operator.slack),
                             ("Camera 1", host, ["me", "pw"], "en7", [(1, 2, 3, 4)], 0.2))
            r.network = ""
            s.add_camera()
            s.name_camera(1, "  UE50   left ")
            s.feel(slack=0.5, cam=1)
            s.rigs[1].host = "127.0.0.1:9"
            s.save()
            s.close()
            s = stage.Stage()
            self.addCleanup(s.close)
            self.assertEqual([(r.name, r.operator.slack) for r in s.rigs], [("Camera 1", 0.2), ("UE50 left", 0.5)])
            self.until(lambda: s.rigs[0].camera)     # it connects by itself
            self.assertIsNone(s.rigs[1].camera)
            s.remove_camera(0)
            self.assertEqual([r.name for r in s.rigs], ["UE50 left"])


class BusyTest(unittest.TestCase):
    """The computer also plays the tracks. That mustn't make the camera sway."""
    def test_comes_to_rest_however_rarely_it_gets_to_look(self):
        for gap in (0.06, 0.12, 0.2, 0.3, 0.45):
            speeds = camera.Speeds(delay=0.15)
            o, steer, at, seen = aim.Operator(), aim.Steer(speeds), [0.0, 0.0], []
            orders, now = [(-9.0, (0, 0))], 0.0
            while now < 20:
                x = min(3.0, 1.3 * now)                          # walks 10 ft, then stands
                spot, speed = o.step((x, 0.0), (1.3 if x < 3 else 0.0, 0.0), 0.05, gap)
                orders.append((now, steer.steps([4 * v for v in spot], [4 * v for v in speed], at, gap)))
                for k in range(round(gap / 0.01)):               # the camera answers 0.15 s late
                    told = [s for when, s in orders if when <= now + 0.01 * k - 0.15][-1]
                    at = [a + speeds.speed(i, s) * 0.01 for i, (a, s) in enumerate(zip(at, told))]
                now += gap
                if now > 12:
                    seen.append(at[0])
            self.assertLess(np.ptp(seen), 0.3, gap)
            self.assertLess(abs(seen[-1] - 12), 1.1, gap)


class CameraTest(unittest.TestCase):
    def setUp(self):
        FakeUE150.asked, FakeUE150.standby, FakeUE150.sim, FakeUE150.slow = [], False, camera.PracticeCamera(), 0
        self.server = HTTPServer(("127.0.0.1", 0), FakeUE150)
        threading.Thread(target=self.server.serve_forever, daemon=True).start()
        self.box = camera.Camera(f"127.0.0.1:{self.server.server_port}")

    def tearDown(self):
        self.server.shutdown()
        self.server.server_close()

    def test_reads_drives_and_leaves_time_between_commands(self):
        pan, tilt = self.box.read()
        self.assertAlmostEqual(pan, 0, delta=0.02)
        self.assertAlmostEqual(tilt, 4, delta=0.02)
        self.box.drive(30, -30)
        time.sleep(0.5)
        self.box.stop()
        after = self.box.read()
        self.assertGreater(after[0], 1)
        self.assertLess(after[1], 3)
        self.assertEqual([c for _, c in self.server.RequestHandlerClass.asked][1:3], ["#PTS8020", "#PTS5050"])
        when = [t for t, _ in FakeUE150.asked]
        self.assertGreater(min(np.diff(when)), 0.040)

    def test_zooms_and_never_leaves_it_zooming(self):
        self.box.pull(30)
        self.assertEqual(FakeUE150.asked[-1][1], "#Z80")
        self.box.stop()
        self.assertEqual([c for _, c in FakeUE150.asked[-2:]], ["#PTS5050", "#Z50"])
        self.assertEqual((self.sim_zooming(), self.box.zooming), (0, 0))

    def sim_zooming(self):
        return FakeUE150.sim.zooming

    def test_the_stage_stops_zooming_by_itself(self):
        show = stage.Stage(remember=False)
        self.addCleanup(show.close)
        show.connect_camera(f"127.0.0.1:{self.server.server_port}")
        show.zoom(-20)
        self.until(lambda: self.sim_zooming() == -20)
        self.assertEqual(self.sim_zooming(), -20)
        self.until(lambda: self.sim_zooming() == 0)  # nobody says so any more: a lost phone
        self.assertEqual(self.sim_zooming(), 0)
        self.assertEqual(sum(c.startswith("#Z") for _, c in FakeUE150.asked), 2)

    def until(self, test, seconds=30):
        end = time.monotonic() + seconds
        while not test() and time.monotonic() < end:
            time.sleep(0.02)

    def test_the_quickest_tap_counts(self):
        """Also with a camera that takes ages to answer."""
        show = stage.Stage(remember=False)
        self.addCleanup(show.close)
        show.connect_camera(f"127.0.0.1:{self.server.server_port}")

        def told(letter):
            said = [c for _, c in list(FakeUE150.asked) if c.startswith(letter)]
            return [c for k, c in enumerate(said) if not k or c != said[k - 1]]      # it may say it again
        for slow in (0, 0, 0.1, 0.3):
            FakeUE150.slow = slow
            time.sleep(0.5)
            FakeUE150.asked.clear()
            show.move(20, 0)
            show.zoom(20)
            time.sleep(0.01)
            show.move(0, 0)
            show.zoom(0)
            self.until(lambda: len(told("#PTS")) > 1 and len(told("#Z")) > 1)
            with self.subTest(slow=slow):
                self.assertEqual(told("#PTS"), ["#PTS7050", "#PTS5050"])
                self.assertEqual(told("#Z"), ["#Z70", "#Z50"])

    def test_says_what_is_wrong(self):
        FakeUE150.standby = True
        with self.assertRaisesRegex(camera.CameraError, "standby"):
            self.box.read()
        with self.assertRaisesRegex(camera.CameraError, "No answer"):
            camera.Camera("127.0.0.1:9").read()
        with self.assertRaises(camera.CameraError):
            camera.Camera("somewhere/else?x=1")

    def test_learns_the_speeds(self):
        made = camera.Speeds.measure(self.box)
        for rate in (0.3, 2.0, 12.0):
            for way in (1, -1):
                got = camera.PracticeCamera.speed(made.step(0, way * rate))
                self.assertAlmostEqual(got * camera.PracticeCamera.QUICK / (way * rate), 1, delta=0.2)
        self.assertEqual(made.step(1, 0.01), 0)
        turned = camera.Speeds([1, 49], [-0.08, -60.0], [0.08, 60.0])      # hung upside down
        self.assertLess(turned.step(0, 5), 0)


class ShareTest(unittest.TestCase):
    def setUp(self):
        self.news = {"status": "scanning", "info": "Firmware 1.02"}
        self.sender = share.Sender(lambda: self.news, port=0)
        self.got = []
        self.far = share.RemoteLidar("127.0.0.1", self.sender.port)
        self.far.listener = lambda start, end, points: self.got.append((start, end, points))
        self.far.start()

    def tearDown(self):
        self.far.close()
        self.sender.close()

    def until(self, test, seconds=5):
        end = time.monotonic() + seconds
        while not test() and time.monotonic() < end:
            time.sleep(0.01)
        self.assertTrue(test())

    def test_readings_arrive_whole_and_at_once(self):
        self.until(lambda: self.sender.receivers)
        turn = practice.turn(3.0)
        sent = time.monotonic()
        self.sender.publish(0.1, turn)
        self.until(lambda: self.got)
        start, end, points = self.got[0]
        self.assertLess(end - sent, 0.3)
        self.assertAlmostEqual(end - start, 0.1, places=3)
        self.assertEqual(len(points), len(turn))
        self.assertLess(np.abs(np.subtract(points, turn)).max(axis=0)[1], 0.3)

    def test_comes_back_after_the_other_mac_restarts(self):
        self.until(lambda: self.sender.receivers)
        port = self.sender.port
        self.sender.close()
        self.until(lambda: self.far.status == "waiting")
        self.assertIn("No connection", self.far.message)
        self.sender = share.Sender(lambda: self.news, port=port)
        self.until(lambda: self.sender.receivers, 8)
        self.sender.publish(0.1, practice.turn(1.0))
        self.until(lambda: self.far.status == "scanning")

    def test_still_listens_after_a_quiet_while(self):
        heard = []
        self.sender.clear = heard.append
        self.until(lambda: self.far.link)
        time.sleep(3.5)
        self.far.clear(True)
        self.until(lambda: heard == [True])

    def test_tells_when_the_lidar_over_there_has_trouble(self):
        self.news = {"status": "error", "message": "Check the cable."}
        self.until(lambda: "Check the cable." in self.far.message)


class AimTest(unittest.TestCase):
    def test_finds_where_the_camera_stands(self):
        rng = np.random.default_rng(4)
        for _ in range(12):
            cx, cy = rng.uniform(-8, 8), rng.uniform(-22, -5)
            h, turn, way = rng.uniform(0.5, 5), rng.uniform(-60, 60), rng.choice([1, -1])

            def angles(p):
                dx, dy = p[0] - cx, p[1] - cy
                return (way * math.degrees(math.atan2(dx, dy)) + turn,
                        2 - math.degrees(math.atan2(h, math.hypot(dx, dy))))
            spots = [(-4, 1), (4, 1), (3.5, 5), (-3.5, 5), (0, 3)]
            saved = [(p[0] + rng.normal(0, 0.03), p[1] + rng.normal(0, 0.03), *angles(p)) for p in spots]
            made = aim.solve(saved)
            for p in rng.uniform((-4, 1), (4, 5), (20, 2)):
                got, want = made.angles(p), angles(p)
                self.assertLess(abs((got[0] - want[0] + 180) % 360 - 180), 1.0)
                self.assertLess(abs(got[1] - want[1]), 1.0)

    def test_needs_spots_that_are_apart(self):
        with self.assertRaises(ValueError):
            aim.solve([(0, 1, 0, 0), (1, 1, 5, 0)])
        with self.assertRaises(ValueError):
            aim.solve([(0, 1, 0, 0), (0.2, 1, 1, 0), (0.1, 1.2, 0, 0)])


class TrackerTest(unittest.TestCase):
    def setUp(self):
        self.rng = np.random.default_rng(1)
        self.t = tracker.Tracker()
        self.t.zone = [[-4.5, 0.5], [4.5, 0.5], [4.5, 5.6], [-4.5, 5.6]]
        self.t.background = tracker.Background.learn([practice.turn(k / 10, False, self.rng) for k in range(50)])

    def run_for(self, start, end):
        for k in range(int(start * 10), int(end * 10)):
            self.t.add(practice.turn(k / 10, True, self.rng), k / 10 + 0.05)
            yield k / 10 + 0.05

    def test_an_empty_stage_stays_empty(self):
        for k in range(100):
            self.t.add(practice.turn(k / 10, False, self.rng), k / 10)
            self.assertEqual([p for p in self.t.people if p.sure], [])

    def test_follows_the_speaker_past_someone_else(self):
        off, held = [], 0
        for when in self.run_for(0, 60):                     # the helper crosses from 10 to 19 s
            p = self.t.followed
            if p and when - p.last < 0.3:
                off.append(np.hypot(*(p.spot - practice.speaker(when))))
            held += p is not None
        self.assertGreater(held, 540)
        self.assertLess(np.median(off), 0.12)
        self.assertLess(np.percentile(off, 95), 0.40)

    def test_ignored_areas_count_for_nothing(self):
        self.t.ignore = [[[-5, 0], [5, 0], [5, 6], [-5, 6]]]
        for _ in self.run_for(0, 5):
            pass
        self.assertEqual(self.t.people, [])

    def test_notices_that_the_lidar_was_moved(self):
        turn = practice.turn(0, False, self.rng)
        self.assertLess(self.t.background.moved(tracker.to_xy(turn)), 0.1)
        turned = [((a + 25) % 360, d) for a, d in turn]
        self.assertGreater(self.t.background.moved(tracker.to_xy(turned)), 0.25)


class SenseTest(unittest.TestCase):
    """Cameras that the app knows nothing about."""

    def drive(self, true, late, seconds=25, every=0.06, steps=(0, 12, -20, 28, -8, 34, -30)):
        speeds, at, told = camera.Speeds(), [0.0, 0.0], [(0.0, (0, 0))]
        for n in range(int(seconds / every)):
            t = n * every
            if n % round(0.9 / every) == 0:
                want = (steps[n // round(0.9 / every) % len(steps)],) * 2
                speeds.told(t, want)
                told.append((t + late, want))
            for k in range(round(every / 0.005)):
                now = [w for when, w in told if when <= t + k * 0.005][-1]
                at = [a + true(axis, now[axis], t) * 0.005 for axis, a in enumerate(at)]
            speeds.saw(t + every, tuple(round(a * camera.UNITS) / camera.UNITS for a in at))
        return speeds

    def close(self, speeds, true, t=1e9):
        for axis in (0, 1):
            for step in (8, 20, 34):
                self.assertAlmostEqual(speeds.speed(axis, step) / true(axis, step, t), 1, delta=0.15)

    def test_senses_speed_delay_and_direction(self):
        typical = camera.PracticeCamera.speed
        true = lambda axis, step, t: typical(step) * (0.5 if axis == 0 else -1.6)
        made = self.drive(true, 0.2)
        self.close(made, true)
        self.assertAlmostEqual(made.delay, 0.2, delta=0.04)
        self.assertTrue(made.sensed)
        again = camera.Speeds(**json.loads(json.dumps(made.save())))
        self.close(again, true)

    def test_a_slow_computer_senses_as_much(self):
        true = lambda axis, step, t: camera.PracticeCamera.speed(step) * 0.6
        quick, slow = (self.drive(true, 0.1, every=every) for every in (0.06, 0.15))
        self.close(slow, true)
        self.assertAlmostEqual(slow.moved[0] / quick.moved[0], 1, delta=0.2)

    def test_notices_when_the_zoom_changes_the_speeds(self):
        typical = camera.PracticeCamera.speed
        true = lambda axis, step, t: typical(step) * (1 if t < 12 else 0.4)
        self.close(self.drive(true, 0.1), true)

    def test_learns_nothing_from_a_camera_that_is_stuck(self):
        before = camera.Speeds().table
        self.assertEqual(self.drive(lambda axis, step, t: 0.0, 0.1).table, before)


class SetupTest(unittest.TestCase):
    def test_practice_leaves_the_real_setup_alone(self):
        with tempfile.TemporaryDirectory() as box, mock.patch.object(stage, "folder", lambda: box):
            s = stage.Stage()
            self.addCleanup(s.close)
            side = [[0.15, -3.0], [9.3, -3.0], [9.3, 3.0], [0.15, 3.0]]
            s.areas(side, [])
            s.tracker.background = tracker.Background([5.0] * 500)
            s.rigs[0].spots = [(1.0, 1.0, 2.0, 3.0)]
            s.save()
            s.connect(stage.PRACTICE)
            self.assertEqual(s.tracker.zone, stage.START)
            self.assertIsNone(s.tracker.background)
            s.connect_camera(stage.PRACTICE)
            s.tracker.background = tracker.Background([9.0] * 720)
            s.connect("net:127.0.0.1")
            self.assertEqual((s.tracker.zone, s.rigs[0].spots, s.rigs[0].camera), (side, [(1.0, 1.0, 2.0, 3.0)], None))
            self.assertEqual(s.tracker.background.far[0], 5.0)


class NetworkTest(unittest.TestCase):
    def setUp(self):
        self.there = [net.Network("en0", "Wi-Fi", "10.0.7.6", "255.255.255.0"),
                      net.Network("en7", "USB LAN", "192.168.0.5", "255.255.255.0")]
        patch = mock.patch.object(net, "networks", lambda: self.there)
        patch.start()
        self.addCleanup(patch.stop)

    def test_says_which_network_an_address_is_on(self):
        self.assertEqual(net.through("192.168.0.5"), "USB LAN")
        self.assertIn("“USB LAN”", net.advice("192.168.0.10:80", "en0"))
        self.assertIn("isn't on a network", net.advice("172.16.0.9"))
        self.assertEqual(net.advice("192.168.0.10", "en7"), "")
        self.assertFalse(net.overlap())
        self.there.append(net.Network("en9", "LAN 2", "192.168.0.6", "255.255.255.0"))
        self.assertTrue(net.overlap())

    def test_never_falls_back_to_another_network(self):
        with self.assertRaisesRegex(camera.CameraError, "en5.*isn't connected"):
            camera.Camera("127.0.0.1:9", network="en5").read()

    def test_offers_the_lidar_on_the_chosen_network_only(self):
        self.there = [net.Network("lo", "Here", "127.0.0.1", "255.0.0.0")]
        sender = share.Sender(lambda: {}, port=0, network="lo")
        self.addCleanup(sender.close)
        for name, hello in (("lo", True), ("en7", False)):
            sender.use(name)
            with socket.create_connection(("127.0.0.1", sender.port), 3) as s:
                s.settimeout(3)
                try:
                    said = s.recv(12)
                except ConnectionError:
                    said = b""
                self.assertEqual(said.startswith(b"stage"), hello)


class PhoneTest(unittest.TestCase):
    def test_a_phone_can_frame_but_not_change_the_setup(self):
        show = stage.Stage(remember=False)
        self.addCleanup(show.close)
        there = [net.Network("lo", "Wi-Fi", "127.0.0.1", "255.0.0.0")]
        with mock.patch.object(net, "networks", lambda: there):
            remote = phone.Phone(show, main.PhoneHandler)
            self.addCleanup(remote.close)
            base, key = remote.url().split("/?k=")

            def ask(path, data=None, key=key):
                r = urllib.request.Request(base + path, data, {"X-Key": key})
                try:
                    return urllib.request.build_opener(urllib.request.ProxyHandler({})).open(r, timeout=5).status
                except urllib.error.HTTPError as e:
                    return e.code
            self.assertEqual(ask("/"), 200)
            self.assertEqual(ask("/", key="guess"), 403)
            self.assertEqual(ask("/move", b'{"pan": 5, "tilt": 0}'), 200)
            self.assertEqual(show.rigs[0].nudge, (5, 0))
            self.assertEqual(ask("/mark", b"{}"), 400)           # no camera yet, and it says so
            for path in ("/camera", "/disconnect", "/network", "/update", "/areas"):
                self.assertEqual(ask(path, b"{}"), 404)
            self.assertIn(b"<svg", remote.code())
            show.networks["phone"] = "en9"                       # chosen, but not there
            self.assertIsNone(remote.url())
            self.assertEqual(ask("/"), 403)


class OutlineTest(unittest.TestCase):
    def walk(self, corners, before=(), after=(), rng=np.random.default_rng(3)):
        """Somebody goes along these corners, a foot inside the edge, not quite straight."""
        way = np.array([*before, *corners, corners[0], *after], float)
        out = [a + (b - a) * k for a, b in zip(way[:-1], way[1:])
               for k in np.arange(0, 1, 0.12 / np.hypot(*(b - a)))]
        return np.array(out) + np.cumsum(rng.normal(0, 0.01, (len(out), 2)), axis=0) * 0.3 + rng.normal(0, 0.04, (len(out), 2))

    def check(self, got, corners, size):
        self.assertLessEqual(len(got), 24)
        self.assertAlmostEqual(outline.area(got) / size, 1, delta=0.08)
        self.assertTrue(tracker.inside(corners, got).all())

    def test_draws_stages_that_are_not_rectangles(self):
        fan = [(1, -2.5), (6, -3), (9, -1.5), (9, 1.5), (6, 2.5), (1, 2)]
        thrust = [(0, 0), (4, 0), (4, -4), (6, -4), (6, 0), (10, 0), (10, 4), (0, 4)]
        round_ = [(5 + 3 * math.cos(a), 3 * math.sin(a)) for a in np.linspace(0, 2 * math.pi, 24, endpoint=False)]
        for corners in (fan, thrust, round_, thrust[::-1]):
            edge = np.hypot(*(np.roll(corners, -1, 0) - np.array(corners)).T).sum()
            size = abs(outline.area(corners)) + 0.3 * edge + math.pi * 0.09
            self.check(outline.shape(self.walk(corners)), corners, size)
            # Coming from the wings, and leaving again, changes nothing.
            path = self.walk(corners, before=[(corners[0][0] - 3, corners[0][1] - 1)], after=[(corners[0][0] - 3, corners[0][1] - 2)])
            self.assertTrue(outline.lap(outline.thin(path))[1])
            self.check(outline.shape(path), corners, size)

    def test_knows_when_it_was_no_way_around(self):
        self.assertIsNone(outline.shape(self.walk([(0, 1), (6, 1)])))
        half = self.walk([(0, 0), (6, 0), (6, 4), (0, 4)])[:80]
        self.assertFalse(outline.lap(outline.thin(half))[1])


class UpdateTest(unittest.TestCase):
    def setUp(self):
        self.box = tempfile.TemporaryDirectory()
        self.addCleanup(self.box.cleanup)
        self.app = updates.Updater("1.5", os.path.join(self.box.name, "Update"), False)
        self.file = b"a new version" * 1000
        self.release = {"tag_name": "v1.10", "assets": [{
            "name": updates.asset(), "size": len(self.file), "browser_download_url": self.app.files + "v1.10/x",
            "digest": "sha256:" + hashlib.sha256(self.file).hexdigest()}]}

    def fetch(self, address, seconds=0):
        return io.BytesIO(json.dumps(self.release).encode() if "api." in address else self.file)

    def test_finds_only_what_is_newer_and_whole(self):
        self.assertEqual(self.app.pick(self.release)[0], "1.10")
        for tag in ("v1.5", "v1.4.9", "nightly"):
            self.assertIsNone(self.app.pick({**self.release, "tag_name": tag}))
        for wrong in ({"browser_download_url": "https://example.com/x"}, {"digest": None}, {"name": "x.zip"}):
            self.assertIsNone(self.app.pick({"tag_name": "v2.0", "assets": [{**self.release["assets"][0], **wrong}]}))

    def test_refuses_a_download_that_was_changed(self):
        with mock.patch.object(updates, "fetch", self.fetch):
            self.app.look()
            with open(self.app.download(), "rb") as f:
                self.assertEqual(f.read(), self.file)
            self.file = b"b" + self.file[1:]
            with self.assertRaises(ValueError):
                self.app.download()

    def test_says_when_the_project_is_private(self):
        with mock.patch.object(updates, "fetch", side_effect=urllib.error.HTTPError("", 404, "", {}, None)):
            self.app.look()
        self.assertIn("private", self.app.note)

    def test_puts_the_new_one_in_place_or_leaves_the_old_one(self):
        place, new = (os.path.join(self.box.name, n) for n in ("app", "new"))
        for path, text in ((place, "old"), (new, "new")):
            with open(path, "w") as f:
                f.write(text)
        with self.assertRaises(OSError):
            updates.put(new + "er", place)
        for text in ("old", "new"):
            with open(place) as f:
                self.assertEqual(f.read(), text)
            updates.put(new, place)
        self.assertEqual(sorted(os.listdir(self.box.name)), ["app", "new"])


class HandsTest(unittest.TestCase):
    """What the lidar sees from the left of somebody at (4, 0): a trunk, and arms reaching out."""

    def play(self, arm, turns=60):
        t = tracker.Tracker()
        t.background = tracker.Background([20.0] * 500)
        rng, off = np.random.default_rng(1), []
        for n in range(turns):
            points = [(4 - tracker.FRONT + 0.6 * y * y, y) for y in np.arange(-0.2, 0.21, 0.05)]
            if n > 15:
                points += arm(n)
            points = np.array(points) + rng.normal(0, 0.008, (len(points), 2))
            r = np.hypot(*points.T)
            t.add(list(zip(np.degrees(np.arctan2(*points.T)) % 360, (r * 1000))), n * 0.1)
            if n > 15:
                off.append(np.hypot(*(t.followed.spot - (4, 0))))
        self.assertEqual(len(t.people), 1)
        return max(off)

    def test_hands_do_not_pull(self):
        for name, arm in {
                "to the side": lambda n: [(3.9, 0.25 + d) for d in np.arange(0, 0.6, 0.06)],
                "at the lidar": lambda n: [(3.85 - d, 0.18) for d in np.arange(0, 0.6, 0.15)],
                "waving": lambda n: [(3.6 + 0.2 * math.sin(n), -0.35 - 0.2 * math.cos(n)), (3.6 + 0.2 * math.sin(n), -0.3)],
        }.items():
            with self.subTest(name):
                self.assertLess(self.play(arm), 0.2)


class SplitTest(unittest.TestCase):
    def test_a_sudden_stop_with_an_arm_out_stays_one_person(self):
        """The arm reaches where they would have been, and must not run off with the shot."""
        t = tracker.Tracker()
        t.background = tracker.Background([20.0] * len(tracker.Background.learn([[(0, 20000)]] * 5).far))
        def turn(points):
            return [(math.degrees(math.atan2(x, y)) % 360, 1000 * (math.hypot(x, y) - tracker.FRONT)) for x, y in points]
        body = lambda x: [(x + d, 4.0) for d in (-0.15, -0.05, 0.05, 0.15)]
        when = x = 0.0
        while x < 2.0:
            t.add(turn(body(x)), when); when += 0.1; x += 0.19
        for k in range(20):
            t.add(turn(body(x) + ([(x + 0.55, 4.0), (x + 0.75, 4.0)] if k < 6 else [])), when); when += 0.1
        self.assertIsNotNone(t.followed)
        self.assertLess(abs(t.followed.spot[0] - x), 0.15)
        self.assertEqual(len([p for p in t.people if p.sure]), 1)


class FreshTest(unittest.TestCase):
    """The lidar's turns end right after whom we follow, so that they're known at once."""
    def test_every_turn_goes_all_around_wherever_it_ends(self):
        turns, out = lidar.Turns(), []
        for k in range(500 * 14):
            cut = None if k < 2000 else 130.0 if k < 4000 else 95.0 if k < 5500 else 340.0
            done = turns.add((k * 0.72 + 3) % 360, 1000 if k % 7 else 0, cut)
            if done:
                out.append((k, done))
        self.assertGreater(len(out), 10)
        for k, points in out:
            self.assertGreater(len(points), 415)
            around = np.sort([a for a, _ in points])
            self.assertLess(np.diff(np.r_[around, around[0] + 360]).max(), 2)
        for (k, _), (after, points) in zip(out, out[1:]):
            self.assertLessEqual(after - k, 760)
        self.assertLess(min(abs(p[-1][0] - 130) for _, p in out), 2)
        self.assertLess(abs(out[-1][1][-1][0] - 340), 2)

    def test_knows_when_the_beam_passed_them(self):
        s = stage.Stage(remember=False)
        self.addCleanup(s.close)
        him = mock.Mock(spot=np.array([1.0, 0.0]))                    # at 90 degrees
        with mock.patch.object(tracker.Tracker, "followed", him):
            points = [((100 + k) % 360, 1000.0) for k in range(360)]
            self.assertAlmostEqual(s._passed(5.0, 5.1, points), 5.1 - 0.1 * 10 / 360, delta=0.002)
            points = [(float(k), 1000.0) for k in range(360)]
            self.assertAlmostEqual(s._passed(5.0, 5.1, points), 5.025, delta=0.002)


class FramingTest(unittest.TestCase):
    def test_points_as_saved_at_every_spot(self):
        spots = [(-3, 1, -10.0, 1.0), (3, 1, 9.0, 1.2), (3, 5, 7.6, 1.5), (-3, 5, -8.8, 1.1), (0, 3, 1.2, 1.4)]
        a = aim.solve(spots).fit(spots)
        for x, y, pan, tilt in spots:
            np.testing.assert_allclose(a.angles((x, y)), (pan, tilt), atol=0.1)

    def test_someone_who_stands_off_the_middle_ends_up_in_it(self):
        o, xs = aim.Operator(), []
        for k in range(150):
            xs.append(float(o.step((0.0 if k < 30 else 0.2, 2), (0, 0), 0.05, 0.1)[0][0]))
        self.assertLess(abs(xs[-1] - 0.2), 0.04)
        self.assertLess(np.diff(xs).max() / 0.1, 0.2)                 # and nobody sees it move


class BrakesTest(unittest.TestCase):
    @staticmethod
    def walk(b, long, seed=0):
        """Walks at 1.3 m/s, then stops within so many seconds. Returns (time since they began to, odds)."""
        r, out = np.random.default_rng(seed), []
        for k in range(26):
            t = k / 10
            u = min(max(0.0, t - 1.5), long)
            at = 1.3 * (min(t, 1.5) + u - u * u / (2 * long))
            now = 1.3 * (1 - u / long) if t > 1.5 else 1.3
            b.see(100 * seed + t, (at + r.normal(0, 0.01), 2 + r.normal(0, 0.01)), (now, 0))
            out.append((t - 1.5, b.odds, b.speed))
        return out

    def test_notices_a_stop_early_and_not_for_nothing(self):
        early = []
        for seed in range(12):
            out = self.walk(tracker.Brakes(), 0.6, seed)
            self.assertLess(np.mean([odds for t, odds, _ in out if t <= 0]), 0.45)
            early.append(next(t for t, odds, _ in out if t > 0 and odds > 0.65))
        self.assertLess(np.mean(early), 0.36)        # long before they stand

    def test_learns_how_somebody_stops(self):
        for long, way in ((0.3, 0), (0.95, 3)):
            b = tracker.Brakes()
            for seed in range(12):
                self.walk(b, long, seed)
            self.assertGreaterEqual(b.stops, 10)
            self.assertAlmostEqual(b.habits.sum(), 1, places=5)
            self.assertGreater(b.habits[[0, 1]].sum() if way == 0 else b.habits[[2, 3]].sum(), 0.6)


class LossTest(unittest.TestCase):
    """What happens when the lidar loses sight of the speaker."""
    ZONE = [(-4, 1), (4, 1), (4, 7), (-4, 7)]

    def setUp(self):
        self.t, self.now = tracker.Tracker(), 0.0
        self.t.zone, self.t.background = self.ZONE, tracker.Background([9.0] * 720)

    def turn(self, *people):
        """The lidar goes round once. Whoever stands in front hides who is behind."""
        a = np.arange(0, 360, 0.72)
        way = np.column_stack((np.sin(np.radians(a)), np.cos(np.radians(a))))
        far = np.full(len(a), 9.0)
        for p in people:
            along = way @ np.array(p, float)
            off = np.dot(p, p) - along ** 2
            hit = (along > 0) & (off < 0.2 ** 2)
            far[hit] = np.minimum(far[hit], along[hit] - np.sqrt(0.2 ** 2 - off[hit]))
        self.now += 0.1
        self.t.add(list(zip(a, far * 1000)), self.now)

    def off(self, who):
        p = self.t.followed
        return 99 if p is None else float(np.hypot(*(p.spot - who)))

    def test_whoever_walks_in_between_is_not_taken_for_them(self):
        him = (0.0, 5.0)
        for _ in range(20):
            self.turn(him)
        for k in range(80):                          # comes in at the edge and stands in the way for long
            self.turn(him, (max(0.0, 3.8 - 0.12 * k), 2.5))
            self.assertLess(self.off(him), 0.7)
        for k in range(30):
            self.turn(him, (-0.12 * k, 2.5))
        self.assertLess(self.off(him), 0.3)

    def test_found_again_at_once_when_they_come_back_elsewhere(self):
        for _ in range(20):
            self.turn((0, 5))
        for _ in range(20):
            self.turn()
        for _ in range(6):
            self.turn((2.5, 4))
        self.assertLess(self.off((2.5, 4)), 0.3)

    def test_who_was_there_beside_them_is_somebody_else(self):
        for _ in range(20):
            self.turn((0, 5), (2.5, 4))
        self.t.follow(min(self.t.people, key=lambda p: abs(p.spot[0])).number)
        for _ in range(10):
            self.turn((0, 5), (2.5, 4))
        for _ in range(50):
            self.turn((2.5, 4))
            self.assertGreater(self.off((2.5, 4)), 1)
        for _ in range(6):
            self.turn((-1, 5), (2.5, 4))
        self.assertLess(self.off((-1, 5)), 0.3)

    def test_a_step_over_the_edge_is_fine_but_not_a_walk_away(self):
        for _ in range(20):
            self.turn((3.7, 4))
        for k in range(12):
            self.turn((3.7 + 0.08 * k, 4))
        for _ in range(40):
            self.turn((4.6, 4))
        self.assertLess(self.off((4.6, 4)), 0.4)
        for k in range(60):
            self.turn((4.6 + 0.08 * k, 4))
        self.assertIsNone(self.t.followed)


class GlideTest(unittest.TestCase):
    def test_is_one_cameras_own_and_is_remembered(self):
        with tempfile.TemporaryDirectory() as box, mock.patch.object(stage, "folder", lambda: box):
            s = stage.Stage()
            s.rigs[0].host = "127.0.0.1:9"
            s.add_camera()
            s.rigs[1].host = "127.0.0.1:10"
            s.feel(0.15, 0.3, 0.03, "glide", cam=1)
            self.assertEqual([r.state()["style"] for r in s.rigs], ["", "glide"])
            s.feel(slack=0.2, cam=1)                 # fine-tuning doesn't end it
            s.save()
            s.close()
            s = stage.Stage()
            self.addCleanup(s.close)
            one, two = (r.operator for r in s.rigs)
            self.assertEqual((one.style, two.style, two.slack), ("", "glide", 0.2))
            self.assertEqual(two.SOFT, aim.Operator.STYLES["glide"]["SOFT"])
            two.style = "lock"
            self.assertEqual((two.SOFT, two.EVEN), (aim.Operator.STYLES["lock"]["SOFT"], aim.Operator.EVEN))
            two.style = ""
            self.assertEqual(two.SOFT, aim.Operator.SOFT)


class OperatorTest(unittest.TestCase):
    def test_small_steps_leave_the_shot_alone(self):
        o = aim.Operator()
        spots = [o.step((0.2 * math.sin(k / 9), 2), (0, 0), 0.05, 0.06)[0] for k in range(200)]
        self.assertLess(np.ptp([p[0] for p in spots]), 0.05)

    def test_walks_along_and_comes_to_rest_without_backing_up(self):
        o, xs = aim.Operator(), []
        for k in range(300):
            t = k * 0.06
            x, v = (0, 0) if t < 1 else (1.2 * (t - 1), 1.2) if t < 5 else (4.8, 0)
            xs.append(float(o.step((x, 2), (v, 0), 0.05, 0.06)[0][0]))
        speed = np.diff(xs) / 0.06
        self.assertLess(abs(np.diff(speed) / 0.06).max(), 9)          # no jerks
        self.assertLess(abs(xs[int(4.8 / 0.06)] - 1.2 * 3.8), 0.45)      # keeps up
        self.assertLess(abs(xs[-1] - 4.8), 0.4)                       # ends about right
        self.assertGreater(speed[int(5.5 / 0.06):].min(), -0.35)      # and only drifts back


if __name__ == "__main__":
    unittest.main()
