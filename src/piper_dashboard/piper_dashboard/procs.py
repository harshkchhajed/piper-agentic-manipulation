"""Start/stop long-running ROS launch files and scripts, each in its own session."""
import asyncio
import collections
import json
import os
import re
import signal
import time

# Sessions we started, so a crashed/killed backend can clean them up on its next start. One file per port
# and owner pid inside: a second dashboard must never treat another *live* dashboard's processes as leftovers.
REGISTRY_FMT = os.path.expanduser("~/.ros/piper_dashboard_groups_{key}.json")
# ros2 launch keeps running when one of its nodes dies; it only logs this line
DIED = re.compile(r"\[ERROR\] \[([^\]]+)\]: process has died")


def _group_pids(sid):
    """All processes in session `sid`. Sessions, not process groups: gazebo moves gzserver/gzclient
    into their own process groups, but they stay in the session start_new_session created."""
    pids = []
    for d in os.listdir("/proc"):
        if d.isdigit():
            try:
                if os.getsid(int(d)) == sid and not _zombie(int(d)):
                    pids.append(int(d))
            except (ProcessLookupError, PermissionError):
                pass
    return pids


def _zombie(pid):
    """Exited but not yet reaped: already dead, must not count as running."""
    try:
        with open(f"/proc/{pid}/stat") as f:
            return f.read().rsplit(")", 1)[1].split()[0] == "Z"
    except (OSError, IndexError):
        return True


def _cmdline(pid):
    try:
        with open(f"/proc/{pid}/cmdline", "rb") as f:
            return f.read().replace(b"\0", b" ").decode(errors="replace")
    except OSError:
        return ""


def group_alive(pgid):
    return bool(_group_pids(pgid))


def kill_group(sid, sig):
    for pid in _group_pids(sid):
        try:
            os.kill(pid, sig)
        except ProcessLookupError:
            pass


class Service:
    def __init__(self, name, command, cwd, ros_setup, on_line, on_change):
        self.name = name
        self.command = command  # callable(ctx) -> str, or str
        self.cwd = cwd
        self.ros_setup = ros_setup
        self.on_line = on_line
        self.on_change = on_change
        self.proc = None
        self.pgid = None
        self.started_at = None
        self.exit_code = None
        self.stopped_by_user = False
        self.dead_children = []  # nodes of this launch that died while the launch kept running
        self.log = collections.deque(maxlen=800)

    @property
    def running(self):
        return self.proc is not None and self.proc.returncode is None

    def status(self):
        return {
            "running": self.running,
            "pid": self.proc.pid if self.running else None,
            "uptime": round(time.time() - self.started_at) if self.running else 0,
            "exit_code": self.exit_code,
            "stopped": self.stopped_by_user,  # exit caused by our own stop(): not an error
            "dead_children": self.dead_children,
        }

    async def start(self, **ctx):
        if self.running:
            return
        if self.pgid and group_alive(self.pgid):  # children of a crashed leader still hold ports/CAN
            await self._reap_group()
        cmd = self.command(**ctx) if callable(self.command) else self.command
        script = f"{self.ros_setup} && exec {cmd}"
        env = dict(os.environ, PYTHONUNBUFFERED="1", RCUTILS_COLORIZED_OUTPUT="0")
        self.exit_code, self.stopped_by_user, self.dead_children = None, False, []
        self._emit(f"$ {cmd}")
        # New session: stop() signals every process in it (launch children, gzserver/gzclient)
        proc = await asyncio.create_subprocess_exec(
            "bash", "-c", script, cwd=self.cwd, env=env, start_new_session=True,
            stdout=asyncio.subprocess.PIPE, stderr=asyncio.subprocess.STDOUT)
        self.proc, self.pgid, self.started_at = proc, proc.pid, time.time()
        self.on_change()
        asyncio.ensure_future(self._pump(proc))

    async def _pump(self, proc):
        while True:
            line = await proc.stdout.readline()
            if not line:
                break
            self._emit(line.decode(errors="replace").rstrip())
        await proc.wait()
        if self.proc is not proc:  # a newer start() already replaced us
            return
        self.exit_code = proc.returncode
        self._emit(f"[exited with code {proc.returncode}]")
        # The launch leader is gone; don't leave its nodes running unsupervised
        if group_alive(proc.pid):
            self._emit("[leader exited; stopping remaining processes in its group]")
            await self._reap_group()
        self.on_change()

    def _emit(self, line):
        m = DIED.search(line)
        if m and not self.stopped_by_user and m.group(1) not in self.dead_children:
            self.dead_children.append(m.group(1))
        self.log.append(line)
        self.on_line(self.name, line)

    async def _reap_group(self):
        pgid = self.pgid
        for sig, wait in ((signal.SIGINT, 10.0), (signal.SIGTERM, 5.0), (signal.SIGKILL, 2.0)):
            kill_group(pgid, sig)
            end = time.time() + wait
            while time.time() < end and group_alive(pgid):
                await asyncio.sleep(0.2)
            if not group_alive(pgid):
                return
            self._emit(f"[group still running after {sig.name}, escalating]")

    async def stop(self):
        if not self.pgid or not (self.running or group_alive(self.pgid)):
            return
        self.stopped_by_user = True
        await self._reap_group()
        if self.running:
            try:
                await asyncio.wait_for(self.proc.wait(), 2.0)
            except asyncio.TimeoutError:
                pass


def _pid_alive(pid):
    try:
        os.kill(pid, 0)
        return True
    except ProcessLookupError:
        return False
    except PermissionError:
        return True


class ProcessManager:
    def __init__(self, on_line, registry_key="default"):
        self.on_line = on_line
        self.services = {}
        self.registry = REGISTRY_FMT.format(key=registry_key)

    def add(self, name, command, cwd, ros_setup):
        self.services[name] = Service(name, command, cwd, ros_setup, self.on_line, self._save)

    def __getitem__(self, name):
        return self.services[name]

    def running(self, name):
        return self.services[name].running

    def status(self):
        return {n: s.status() for n, s in self.services.items()}

    async def stop_all(self):
        await asyncio.gather(*(s.stop() for s in self.services.values()))
        self._save()

    def _save(self):
        live = {n: {"pgid": s.pgid, "cmd": s.log[0] if s.log else ""}
                for n, s in self.services.items() if s.pgid and group_alive(s.pgid)}
        try:
            os.makedirs(os.path.dirname(self.registry), exist_ok=True)
            with open(self.registry, "w") as f:
                json.dump({"owner_pid": os.getpid(), "groups": live}, f)
        except OSError:
            pass

    def leftovers(self):
        """Sessions recorded by a previous backend on this port that is no longer running, whose
        processes are still alive and still look like ours. Never touches a live dashboard's processes."""
        try:
            with open(self.registry) as f:
                rec = json.load(f)
        except (OSError, ValueError):
            return {}
        owner = rec.get("owner_pid") if isinstance(rec, dict) else None
        if not isinstance(owner, int) or owner == os.getpid() or _pid_alive(owner):
            return {}  # unknown format, ourselves, or its dashboard is still running: not leftovers
        out = {}
        for name, g in (rec.get("groups") or {}).items():
            pids = _group_pids(g.get("pgid", -1))
            if any(("ros2" in _cmdline(p) or "final.py" in _cmdline(p) or "final_lowlat.py" in _cmdline(p) or "gz" in _cmdline(p)) for p in pids):
                out[name] = g["pgid"]
        return out

    @staticmethod
    async def kill_leftovers(groups):
        for pgid in groups.values():
            kill_group(pgid, signal.SIGINT)
        await asyncio.sleep(5)
        for pgid in groups.values():
            kill_group(pgid, signal.SIGKILL)
