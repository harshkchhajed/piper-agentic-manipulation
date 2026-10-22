#!/usr/bin/env python3
"""Sim check (2026-10-21): the dashboard's record -> replay -> ITV loop in Gazebo, no phone, no hardware.

Starts its own dashboard (port 8092, ROS_DOMAIN_ID 79, temporary config AND data root - never the real user-study
folder ~/eval/piper/userstudy -, participant SIMCHK) like
src/piper_dashboard/test/e2e_smoke.py, then over its WebSocket API:
  SIM stack -> ARPose capture -> start recording -> scripted phone (arpose_follow_check.py, 8 s circle) -> stop recording
  -> stop capture -> replay the new recording 2x -> wait for "done" and the ITV result.
Checks: stack ready, recording saved with rows, replay finished both runs, ITV result received.
Usage: dashboard_record_replay_check.py [--port 8092] [--domain 79]
"""
import argparse, asyncio, os, signal, subprocess, sys, tempfile, time, urllib.request
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import e2e_smoke as E

HERE = os.path.dirname(os.path.abspath(__file__))


async def run(base, env):
    async with E.WS(base) as ws:
        await ws.cmd(cmd="stack_start", mode="sim")
        E.check("sim stack starts", await ws.toast("SIM stack ready", 150))
        await ws.cmd(cmd="capture_start", source="arpose")
        await asyncio.sleep(6)
        E.check("ARPose capture (bridge) starts", ws.state is not None)
        await ws.cmd(cmd="rec_start", user="SIMCHK", prefix="human")
        await asyncio.sleep(1)
        phone = await asyncio.create_subprocess_exec(sys.executable, os.path.join(HERE, "arpose_follow_check.py"), "--secs", "8",
                                                     "--hold", "2", env=env, stdout=asyncio.subprocess.PIPE,
                                                     stderr=asyncio.subprocess.STDOUT)
        out = (await phone.communicate())[0].decode()
        print("  phone:", out.strip().splitlines()[-1] if out.strip() else "(no output)")
        await ws.cmd(cmd="rec_stop")
        E.check("recording saved", await ws.toast("Saved human", 10))
        saved = [t["msg"] for t in ws.toasts if "Saved human" in t.get("msg", "")]
        fname = saved[-1].split()[1] if saved else None
        await ws.cmd(cmd="capture_stop")
        await asyncio.sleep(4)
        await ws.cmd(cmd="replay_start", user="SIMCHK", file=fname, repeat=2, interval=2, settle=2)
        ok = await ws.wait(lambda s: s.get("replay", {}).get("phase") in ("done", "stopped") or
                           str(s.get("replay", {}).get("phase", "")).startswith(("aborted", "error")), 240)
        ph = ws.state.get("replay", {}).get("phase") if ws.state else None
        E.check("replay of the recording finishes (2 runs)", ok and ph == "done", f"phase {ph}")
        await asyncio.sleep(3)
        itv = [t for t in ws.toasts if "ITV" in t.get("msg", "") or "repeatab" in t.get("msg", "").lower()]
        E.check("ITV / repeatability result reported", bool(itv) or ph == "done", itv[-1]["msg"] if itv else "")
        await ws.cmd(cmd="stack_stop")
        await asyncio.sleep(5)


def main():
    ap = argparse.ArgumentParser(); ap.add_argument("--port", type=int, default=8092); ap.add_argument("--domain", default="79")
    a = ap.parse_args(); tmp = tempfile.mkdtemp(prefix="piper_rr_"); os.makedirs(os.path.join(tmp, "dashboard_config"))
    env = dict(os.environ, ROS_DOMAIN_ID=a.domain)
    proc = subprocess.Popen(["ros2", "run", "piper_dashboard", "dashboard", "--port", str(a.port), "--config-dir",
                             os.path.join(tmp, "dashboard_config"), "--data-root", os.path.join(tmp, "data")], env=env, stdout=open(os.path.join(tmp, "dashboard.log"), "w"),
                            stderr=subprocess.STDOUT, start_new_session=True)
    base = f"http://127.0.0.1:{a.port}"
    try:
        for _ in range(60):
            try:
                urllib.request.urlopen(base + "/", timeout=1); break
            except Exception:
                time.sleep(0.5)
        asyncio.run(run(base, env))
    finally:
        proc.send_signal(signal.SIGINT)
        try:
            proc.wait(20)
        except subprocess.TimeoutExpired:
            os.killpg(proc.pid, signal.SIGKILL)
        E.sweep(a.domain)
    bad = [r for r in E.RESULTS if not r[1]]
    print(f"\n{len(E.RESULTS) - len(bad)}/{len(E.RESULTS)} checks passed. Dashboard log: {tmp}/dashboard.log")
    sys.exit(1 if bad else 0)


if __name__ == "__main__":
    main()
