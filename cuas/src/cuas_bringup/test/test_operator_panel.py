"""Contract tests for the HITL operator panel (no ROS required)."""

from __future__ import annotations

import json
import subprocess
import sys
import time
import unittest
import urllib.error
import urllib.request
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
OP = ROOT / "operator"
SCRIPT = ROOT / "scripts" / "operator_panel.py"

REQUIRED_TOPICS = {
    "/cuas/seeker/image",
    "/cuas/seeker/measurement",
    "/cuas/ground/designate",
    "/cuas/onboard/request_arm_takeoff",
    "/cuas/ground/operator_command",
}


class TestOperatorPanelAssets(unittest.TestCase):
    def test_foxglove_layout_pins(self) -> None:
        layout = json.loads((OP / "foxglove_layout.json").read_text())
        blob = json.dumps(layout)
        for topic in REQUIRED_TOPICS:
            self.assertIn(topic, blob, f"layout missing {topic}")
        cfg = layout["configById"]
        self.assertEqual(cfg["Image!seeker"]["imageMode"]["imageTopic"], "/cuas/seeker/image")
        self.assertEqual(cfg["Gauge!lockq"]["path"], "/cuas/seeker/measurement.quality")
        self.assertEqual(cfg["Indicator!class"]["path"], "/cuas/seeker/measurement.classification")
        labels = {r["label"] for r in cfg["Indicator!class"]["rules"]}
        self.assertIn("DRONE", labels)
        self.assertIn("BIRD", labels)
        self.assertEqual(cfg["ServiceCall!designate"]["serviceName"], "/cuas/ground/designate")
        self.assertEqual(cfg["ServiceCall!arm"]["serviceName"], "/cuas/onboard/request_arm_takeoff")
        self.assertEqual(cfg["Publish!abort"]["topicName"], "/cuas/ground/operator_command")
        abort = json.loads(cfg["Publish!abort"]["value"])
        self.assertEqual(abort["command"], 3)
        publishes = [k for k in cfg if k.startswith("Publish!")]
        self.assertEqual(publishes, ["Publish!abort"])
        self.assertEqual(cfg["Publish!abort"]["datatype"], "cuas_msgs/msg/OperatorCommand")

    def test_html_controls(self) -> None:
        html = (OP / "operator_panel.html").read_text()
        for needle in (
            "Tracks",
            "EAGLE-1",
            "SCOUT ISR",
            "Mission",
            "DESIGNATE",
            "ARM",
            "FIRE",
            "ABORT",
            "Scout ISR",
            "/cuas/seeker/image",
            "Speed / Alt",
            "btnFire",
            "cursor-lla",
            "btn-world",
            "btn-reset",
            "tile.openstreetmap.org",
            "pip-hud",
            "pip-tgo",
        ):
            self.assertIn(needle, html)
        self.assertIn("id=\"btnFire\"", html)


class TestOperatorPanelArgs(unittest.TestCase):
    def test_parse_known_args_ignores_ros_args(self) -> None:
        import importlib.util

        spec = importlib.util.spec_from_file_location("cuas_operator_panel", SCRIPT)
        self.assertIsNotNone(spec)
        self.assertIsNotNone(spec.loader)
        mod = importlib.util.module_from_spec(spec)
        spec.loader.exec_module(mod)
        args = mod.parse_panel_args(
            [
                "--host",
                "127.0.0.1",
                "--port",
                "18088",
                "--static-only",
                "--ros-args",
                "-r",
                "__node:=cuas_operator_panel",
            ]
        )
        self.assertEqual(args.host, "127.0.0.1")
        self.assertEqual(args.port, 18088)
        self.assertTrue(args.static_only)


class TestOperatorPanelHttp(unittest.TestCase):
    def test_static_server_designate_arm_abort(self) -> None:
        proc = subprocess.Popen(
            [sys.executable, str(SCRIPT), "--static-only", "--host", "127.0.0.1", "--port", "18088"],
            stdout=subprocess.PIPE,
            stderr=subprocess.PIPE,
        )
        try:
            html = None
            for _ in range(40):
                try:
                    with urllib.request.urlopen("http://127.0.0.1:18088/", timeout=0.5) as r:
                        html = r.read().decode()
                    break
                except (urllib.error.URLError, ConnectionError, TimeoutError):
                    time.sleep(0.05)
            self.assertIsNotNone(html)
            self.assertIn("DESIGNATE", html)
            self.assertIn("Tracks", html)
            self.assertIn("SCOUT ISR", html)
            self.assertIn("btnFire", html)
            self.assertIn("/cuas/seeker/image", html)

            def post(path: str, body: dict) -> dict:
                req = urllib.request.Request(
                    "http://127.0.0.1:18088" + path,
                    data=json.dumps(body).encode(),
                    headers={"Content-Type": "application/json"},
                    method="POST",
                )
                with urllib.request.urlopen(req, timeout=2) as r:
                    return json.loads(r.read().decode())

            bird = post("/api/designate", {"track_id": 7, "classification": 2, "engage_authorized": True})
            self.assertFalse(bird["ok"])
            named = post("/api/designate", {"track_id": 7, "classification": "drone", "engage_authorized": True})
            self.assertTrue(named["ok"], named)
            des = post("/api/designate", {"track_id": 7, "classification": 1, "engage_authorized": True})
            self.assertTrue(des["ok"])
            arm = post("/api/arm", {"track_id": 7})
            self.assertTrue(arm["ok"])
            bird_fire = post("/api/fire", {"track_id": 7, "classification": "bird"})
            self.assertFalse(bird_fire["ok"])
            person_fire = post("/api/fire", {"track_id": 7, "classification": "person"})
            self.assertFalse(person_fire["ok"])
            fire = post("/api/fire", {"track_id": 7})
            self.assertTrue(fire["ok"])
            self.assertTrue(fire.get("sil_intercept") or fire.get("intercept"))
            with urllib.request.urlopen("http://127.0.0.1:18088/api/status", timeout=1) as r:
                mid = json.loads(r.read().decode())
            self.assertEqual((mid.get("intercept") or {}).get("phase"), "closing")
            pip = mid.get("intercept_point") or {}
            self.assertIn("feasible", pip)
            self.assertIn("t_go_s", pip)
            rst = post("/api/reset", {})
            self.assertTrue(rst["ok"])
            abort = post("/api/abort", {"track_id": 7})
            self.assertTrue(abort["ok"])
            with urllib.request.urlopen("http://127.0.0.1:18088/api/status", timeout=1) as r:
                status = json.loads(r.read().decode())
            self.assertEqual(status["mode"], 6)
            self.assertEqual(status["seeker_image_topic"], "/cuas/seeker/image")
            self.assertIn("air_mode", status)
            self.assertTrue(any(a.get("callsign") == "EAGLE-1" for a in status.get("assets") or []))
            with urllib.request.urlopen("http://127.0.0.1:18088/api/seeker.bmp", timeout=1) as r:
                bmp = r.read()
            self.assertTrue(bmp.startswith(b"BM"))
            with urllib.request.urlopen("http://127.0.0.1:18088/foxglove_layout.json", timeout=1) as r:
                layout = json.loads(r.read().decode())
            self.assertIn("Image!seeker", layout["configById"])
        finally:
            proc.terminate()
            try:
                proc.wait(timeout=2)
            except subprocess.TimeoutExpired:
                proc.kill()


if __name__ == "__main__":
    unittest.main()
