#!/usr/bin/env python3
"""End-to-end smoke test of the dashboard on this PC. No robot, no camera, no phone needed.

Starts its OWN dashboard (separate port and ROS_DOMAIN_ID, temporary layouts folder), so a dashboard you
already have running is not touched. Sections:
  base    HTTP page, layouts API, websocket state            (a few seconds)
  sim     Gazebo robot stack: joints flow, orientation fields, Home pose, stop   (~1.5 min)
  arcv    AR-CV on a recorded camera file (--bag): pose rate, video fps, key relay, clean stop (~1 min)
Usage (ROS sourced):  python3 e2e_smoke.py [--sim] [--bag ~/AR-CV/l515_use_24s.bag] [--port 8091]
Exit code 0 = every check passed. Needs the AR-CV venv for the arcv section.
"""
import argparse
import asyncio
import json
import os
import signal
import subprocess
import sys
import tempfile
import time
import urllib.request

import aiohttp

RESULTS = []


def check(name, ok, detail=""):
    RESULTS.append((name, bool(ok), detail))
    print(f"[{'PASS' if ok else 'FAIL'}] {name}" + (f"  ({detail})" if detail else ""), flush=True)
    return ok


class WS:
    def __init__(self, base):
        self.base, self.state, self.toasts, self.syncs = base, None, [], []

    async def __aenter__(self):
        self.s = aiohttp.ClientSession()
        self.ws = await self.s.ws_connect(self.base + "/ws")
        self.task = asyncio.ensure_future(self._pump())
        for _ in range(100):
            if self.state:
                break
            await asyncio.sleep(0.1)
        return self

    async def __aexit__(self, *a):
        self.task.cancel()
        await self.ws.close()
        await self.s.close()

    async def _pump(self):
        async for m in self.ws:
            if m.type != aiohttp.WSMsgType.TEXT:
                continue
            d = json.loads(m.data)
            if d.get("type") == "state":
                self.state = d
            elif d.get("type") == "sync":
                getattr(self, "syncs", []).append(d)
            elif d.get("type") == "toast":
                self.toasts.append(d)

    async def cmd(self, **kw):
        await self.ws.send_json(kw)

    async def wait(self, cond, timeout, step=0.3):
        t = time.time()
        while time.time() - t < timeout:
            if self.state and cond(self.state):
                return True
            await asyncio.sleep(step)
        return False

    async def toast(self, text, timeout):
        t = time.time()
        while time.time() - t < timeout:
            if any(text in x.get("msg", "") for x in self.toasts):
                return True
            await asyncio.sleep(0.3)
        return False


async def section_base(base, ws):
    html = urllib.request.urlopen(base + "/", timeout=5).read().decode()
    check("page served", "PiPER Mission Control" in html and "guideModal" in html)
    j = json.load(urllib.request.urlopen(base + "/api/layouts", timeout=5))
    check("layouts API", isinstance(j.get("layouts"), list) and "error" not in j)
    st = ws.state
    check("websocket state has the expected keys", st and all(k in st for k in
          ("robot", "capture", "rates", "joints", "ee", "ee_q", "ee_rpy", "services", "recording", "replay")))
    check("starts with no robot and no capture", st["robot"] == "offline" and not st["capture"])
    await asyncio.sleep(8)   # let the CPU probe collect a few timings
    cpu = ws.state.get("cpu") or {}
    check("CPU throttle probe reports (not throttled on a healthy machine)", "slowdown" in cpu and not cpu["throttled"], f"slowdown {cpu.get('slowdown')}x")
    ws.syncs = []
    await ws.cmd(cmd="sync_mark", label="e2e")
    ok = False
    for _ in range(30):
        await asyncio.sleep(0.1)
        if ws.syncs:
            ok = True; break
    check("SYNC mark: broadcast with a timestamp near now", ok and abs(ws.syncs[0]["t"] - time.time()) < 5)


async def section_sim(base, ws):
    await ws.cmd(cmd="stack_start", mode="sim")
    check("sim stack starts", await ws.toast("SIM stack ready", 150), "Gazebo + IK")
    ok = await ws.wait(lambda s: s["robot"] == "sim" and s["ee"] and all(v is not None for v in s["joints"]), 20)
    check("joints and end-effector pose flow", ok)
    st = ws.state
    check("end-effector orientation published", st["ee_q"] and abs(sum(v * v for v in st["ee_q"]) - 1) < 1e-3)
    ws.toasts.clear()
    await ws.cmd(cmd="home")
    check("home pose reached", await ws.toast("At home pose", 60))
    await ws.wait(lambda s: s["ee"] is not None, 5)
    e = ws.state["ee"]
    check("home pose is where it should be (0.056, 0, 0.213)", e and abs(e[0] - 0.0561) < 0.01 and abs(e[1]) < 0.01 and abs(e[2] - 0.2132) < 0.01, str(e))
    await ws.cmd(cmd="stack_stop")
    check("sim stack stops", await ws.wait(lambda s: s["robot"] == "offline", 30))


async def section_arcv(base, ws, bag):
    await ws.cmd(cmd="capture_start", source="arcv", engine="fast")
    check("AR-CV capture starts", await ws.toast("Capture started", 20))
    flowing = await ws.wait(lambda s: s["rates"]["raw"] > 20, 90)
    check("poses flow at >20 Hz from the recorded camera file", flowing, f"{ws.state['rates']['raw']} Hz")
    frames = 0
    async with aiohttp.ClientSession() as s:
        async with s.ws_connect(base + "/video") as v:
            await v.send_json({"key": "h"})
            await v.send_json({"key": "q"})   # must be refused by the whitelist
            t = time.time()
            while time.time() - t < 5:
                try:
                    m = await v.receive(timeout=1)
                except asyncio.TimeoutError:
                    continue
                if m.type == aiohttp.WSMsgType.BINARY and m.data[:2] == b"\xff\xd8":
                    frames += 1
    check("video relayed at >15 fps", frames / 5 > 15, f"{frames / 5:.1f} fps")
    await ws.cmd(cmd="capture_stop")
    check("capture stops", await ws.wait(lambda s: not s["capture"], 15))


async def main_async(a, base):
    async with WS(base) as ws:
        await section_base(base, ws)
        if a.sim:
            await section_sim(base, ws)
        if a.bag:
            await section_arcv(base, ws, a.bag)


def sweep(domain):
    """Kill anything still alive that was started with this test's ROS_DOMAIN_ID (children the dashboard did not stop)."""
    time.sleep(2)
    for pid in [p for p in os.listdir("/proc") if p.isdigit()]:
        try:
            if f"ROS_DOMAIN_ID={domain}" in open(f"/proc/{pid}/environ").read().split("\0") and int(pid) != os.getpid():
                os.kill(int(pid), signal.SIGKILL)
        except (OSError, ValueError):
            pass


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--port", type=int, default=8091)
    ap.add_argument("--sim", action="store_true", help="also run the Gazebo section")
    ap.add_argument("--bag", help="also run the AR-CV section on this recorded .bag file")
    ap.add_argument("--domain", default="78", help="ROS_DOMAIN_ID for the test instance")
    a = ap.parse_args()
    tmp = tempfile.mkdtemp(prefix="piper_e2e_")
    os.makedirs(os.path.join(tmp, "dashboard_config"))
    env = dict(os.environ, ROS_DOMAIN_ID=a.domain)
    extra = ["--arcv-extra", f"--bag {os.path.expanduser(a.bag)} --auto-origin"] if a.bag else []
    proc = subprocess.Popen(["ros2", "run", "piper_dashboard", "dashboard", "--port", str(a.port), "--config-dir", os.path.join(tmp, "dashboard_config"), *extra],
                            env=env, stdout=open(os.path.join(tmp, "dashboard.log"), "w"), stderr=subprocess.STDOUT,
                            start_new_session=True)
    base = f"http://127.0.0.1:{a.port}"
    try:
        for _ in range(60):
            try:
                urllib.request.urlopen(base + "/", timeout=1)
                break
            except Exception:
                time.sleep(0.5)
        asyncio.run(main_async(a, base))
    finally:
        proc.send_signal(signal.SIGINT)
        try:
            proc.wait(20)
        except subprocess.TimeoutExpired:
            os.killpg(proc.pid, signal.SIGKILL)
        sweep(a.domain)
    bad = [r for r in RESULTS if not r[1]]
    print(f"\n{len(RESULTS) - len(bad)}/{len(RESULTS)} checks passed. Dashboard log: {tmp}/dashboard.log")
    sys.exit(1 if bad else 0)


if __name__ == "__main__":
    main()
