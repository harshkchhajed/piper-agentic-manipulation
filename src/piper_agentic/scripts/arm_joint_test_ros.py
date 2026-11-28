#!/usr/bin/env python3
"""Hardware test A2 over ROS 2 (user 2026-10-20: joint commands through the piper ROS node, not the SDK). Arm moves!

Needs the piper driver with its default topic contract (commands /joint_states, feedback /joint_states_single), e.g.
the dashboard's REAL stack or: ros2 launch piper start_single_piper.launch.py. Other feedback topic: --fb TOPIC.
Commands are sensor_msgs/JointState as the user's example: joint1..joint7 (rad; joint7 = gripper 0.01), velocity[6] =
speed % (1..100), effort[6] = 0.5, frame piper_single.

Sequence: all 6 motors enabled (enable_srv) -> SAFE pose (raised clear of the table) -> each step of --steps (joint,
deg) out and back from the safe pose -> SAFE pose -> ZERO pose, holding `--pause` s between moves; motors stay enabled at the end
(user 10-20: do not disable; never cut the motors with the arm in the air).
GUARDS (any trips -> hold the measured pose, stop sending new targets, leave the motors enabled, exit 2):
  * before moving: all six motors enabled, no arm error / limit flag
  * every move: each joint within TRACK_TOL of its target after the expected move time (+1 s); joints that should not
    move stay within STILL_TOL; no joint leaves its start-target corridor by > CORRIDOR (overshoot, a limp joint falling); targets not within LIMIT_MARGIN of a limit; no error / limit flag; feedback fresh (< 0.5 s)
Usage: arm_joint_test_ros.py [--speed 10] [--pause 2] [--sweep: steps up to 60 deg] [--steps 6:10,5:10] [--safe 0,0.5,-0.5,0,0,0] [--fb /joint_states_single] [--dry]  -> ~/piper_agentic_logs/arm_ros_<tag>.csv
"""
import math, os, sys, time
import numpy as np
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import JointState
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import arm_cli

LIM = np.radians([[-150, 150], [0, 180], [-170, 0], [-100, 100], [-70, 70], [-120, 120]])
TRACK_TOL, STILL_TOL, LIMIT_MARGIN, CORRIDOR = math.radians(3), math.radians(1.5), math.radians(5), math.radians(1.5)
OUTD = os.path.expanduser(os.environ.get('PIPER_AGENTIC_LOGS', '~/piper_agentic_logs'))


class Abort(Exception):
    pass


class Tester(Node):
    def __init__(self, speed, cmd_topic='/joint_states', fb_topic='/joint_states_single'):
        super().__init__('arm_joint_test')
        self.speed, self.q, self.t_fb, self.log, self.t0 = speed, None, 0.0, [], time.time()
        self.pub = self.create_publisher(JointState, cmd_topic, 10)          # piper node's joint_ctrl_single
        self.create_subscription(JointState, fb_topic, self._fb, 10)         # dashboard driver: /joint_states_single
        self.status = None
        try:
            from piper_msgs.msg import PiperStatusMsg
            self.create_subscription(PiperStatusMsg, '/arm_status', lambda m: setattr(self, 'status', m), 10)
        except Exception:
            self.get_logger().warn('piper_msgs not importable: no arm-status guard')

    def _fb(self, m):
        d = dict(zip(m.name, m.position))
        if all(f'joint{i}' in d for i in range(1, 7)):
            self.q = np.array([d[f'joint{i}'] for i in range(1, 7)]); self.t_fb = time.time()
            self.grip = d.get('gripper')                                     # opening feedback (m), if a gripper is fitted

    def spin_for(self, secs):
        t = time.time() + secs
        while time.time() < t:
            rclpy.spin_once(self, timeout_sec=0.01)

    arm_only = False   # True: joints 1-6 only (the driver then leaves the gripper alone); speed % stays in velocity[6]

    def send(self, q):
        m = JointState(); m.header.stamp = self.get_clock().now().to_msg(); m.header.frame_id = 'piper_single'
        if self.arm_only:
            m.name = [f'joint{i}' for i in range(1, 7)]; m.position = [float(v) for v in q]
        else:
            m.name = [f'joint{i}' for i in range(1, 8)]; m.position = [float(v) for v in q] + [0.01]
            m.effort = [0.0] * 6 + [0.5]
        m.velocity = [0.0] * 6 + [float(self.speed)]; self.pub.publish(m)

    def check_status(self):
        s = self.status
        if s is None:
            return
        if getattr(s, 'err_code', 0) or any(getattr(s, f'joint_{i}_angle_limit', False) for i in range(1, 7)):
            raise Abort(f'arm error / limit flag: err_code {getattr(s, "err_code", "?")}')

    def move(self, tgt, name, moving):
        """Go to tgt (rad, 6) with the guards; returns when every joint is within 0.3 deg or raises Abort."""
        lo, hi = LIM[:, 0] + LIMIT_MARGIN, LIM[:, 1] - LIMIT_MARGIN
        bad = [i + 1 for i in range(6) if not (lo[i] <= tgt[i] <= hi[i]) and abs(tgt[i]) > 1e-9]
        if bad:
            raise Abort(f'{name}: target of joint(s) {bad} within {math.degrees(LIMIT_MARGIN):.0f} deg of a limit')
        q0 = self.q.copy(); dq = np.abs(tgt - q0)
        v_exp = math.radians(max(1.5, 1.7 * self.speed))            # measured peak: ~22 deg/s at 10 %, ~52 at 30 % (j6)
        t_exp = float(dq.max() / v_exp) + 1.0; t_start = time.time(); still = dq < math.radians(0.5)
        self.get_logger().info(f'{name}: max joint move {math.degrees(dq.max()):.1f} deg, expected {t_exp:.1f} s')
        while True:
            self.send(tgt); self.spin_for(0.05); now = time.time()
            if now - self.t_fb > 0.5:
                raise Abort(f'{name}: joint feedback stale')
            self.check_status()
            q = self.q; self.log.append([now - self.t0, *tgt, *q])
            out = [i + 1 for i in range(6) if q[i] < min(q0[i], tgt[i]) - CORRIDOR or q[i] > max(q0[i], tgt[i]) + CORRIDOR]
            if out:                                    # overshoot or a limp joint falling (j5, 10-20): never chase it
                raise Abort(f'{name}: joint(s) {out} left the start-target corridor ({np.round(np.degrees(q), 1)} deg)')
            drift = [i + 1 for i in range(6) if still[i] and abs(q[i] - q0[i]) > STILL_TOL]
            if drift:
                raise Abort(f'{name}: joint(s) {drift} moved but should not ({np.round(np.degrees(q - q0), 2)} deg)')
            err = np.abs(q - tgt)
            if err.max() < math.radians(0.3):
                return now - t_start
            if now - t_start > t_exp and err.max() > TRACK_TOL:
                raise Abort(f'{name}: not following (error {np.round(np.degrees(err), 1)} deg after {now - t_start:.1f} s)')
            if now - t_start > t_exp + 5.0:
                raise Abort(f'{name}: did not settle within 0.3 deg ({np.round(np.degrees(err), 2)} deg)')

    def pause(self, secs):
        """Hold the last target `secs` s between tests (guards stay active: a joint drifting > STILL_TOL aborts)."""
        tgt, t = np.array(self.log[-1][1:7]), time.time() + secs
        while time.time() < t:
            self.send(tgt); self.spin_for(0.05); self.check_status()
            if time.time() - self.t_fb > 0.5:
                raise Abort('pause: joint feedback stale')
            if np.abs(self.q - tgt).max() > STILL_TOL + math.radians(0.3):
                raise Abort(f'pause: drifting from the held pose ({np.round(np.degrees(self.q - tgt), 2)} deg)')
            self.log.append([time.time() - self.t0, *tgt, *self.q])

    def hold_here(self):
        if self.q is not None:
            for _ in range(10):
                self.send(self.q.copy()); self.spin_for(0.05)


def call_enable(node, on):
    from piper_msgs.srv import Enable
    cli = node.create_client(Enable, '/enable_srv')
    if not cli.wait_for_service(timeout_sec=3.0):
        raise Abort('enable_srv not available')
    req = Enable.Request(); req.enable_request = bool(on); fut = cli.call_async(req)
    t = time.time() + 8.0
    while not fut.done() and time.time() < t:
        rclpy.spin_once(node, timeout_sec=0.05)
    if not fut.done() or not fut.result().enable_response:
        raise Abort(f"enable_srv({on}) failed")


def main():
    arm_cli.strict_args(__doc__, ('--speed', '--pause', '--steps', '--safe', '--fb'), ('--sweep', '--dry'))
    fa = lambda k, d: type(d)(sys.argv[sys.argv.index(k) + 1]) if k in sys.argv else d
    speed = fa('--speed', 10); assert 1 <= speed <= 30, 'speed 1..30 %'
    steps = [(int(a), float(b)) for a, b in (s.split(':') for s in fa('--steps', '6:10,5:10').split(','))]
    cap = 60 if '--sweep' in sys.argv else 15                            # --sweep: wrist range check (user 10-20)
    assert all(j in (4, 5, 6) and abs(d) <= cap for j, d in steps), f'steps: wrist joints 4-6 only, |deg| <= {cap}'
    safe = np.array([float(v) for v in fa('--safe', '0,0.5,-0.5,0,0,0').split(',')]); pause = fa('--pause', 2.0)
    fb = fa('--fb', '/joint_states_single')
    if '--dry' in sys.argv:
        print(f'dry run: SAFE {safe}, steps {steps} (deg), pause {pause} s, ZERO; nothing sent'); return
    rclpy.init(); arm_cli.sigterm_as_interrupt(); n = Tester(speed, fb_topic=fb); rc = 0; zero = np.zeros(6)
    try:
        n.spin_for(1.5)
        if n.q is None:
            raise Abort(f'no joint feedback on {fb}')
        n.get_logger().info(f'start pose {np.round(np.degrees(n.q), 2)} deg'); n.check_status()
        call_enable(n, True); n.get_logger().info('all six motors enabled')
        n.move(safe, 'SAFE', True); n.pause(pause)
        for j, d in steps:
            tgt = safe.copy(); tgt[j - 1] += math.radians(d)
            t_up = n.move(tgt, f'j{j} {d:+.0f} deg', True); n.pause(pause)
            t_bk = n.move(safe, f'j{j} back', True); n.pause(pause)
            n.get_logger().info(f'j{j}: out {t_up:.2f} s, back {t_bk:.2f} s')
        n.move(zero, 'ZERO', True); n.pause(pause)
        n.get_logger().info('done: holding the zero pose, motors stay enabled (user 10-20: do not disable)')
    except (Abort, KeyboardInterrupt, Exception) as e:     # any failure: hold the pose (SIGTERM arrives as KeyboardInterrupt)
        rc = 2; n.get_logger().error(f'ABORT: {e} -> holding the measured pose, motors stay ENABLED'); n.hold_here()
    finally:
        os.makedirs(OUTD, exist_ok=True); fn = os.path.join(OUTD, f"arm_ros_s{speed}_{time.strftime('%H%M%S')}.csv")
        if n.log:
            np.savetxt(fn, np.array(n.log), delimiter=',', fmt='%.5f',
                       header='t,' + ','.join(f'cmd{i}' for i in range(1, 7)) + ',' + ','.join(f'q{i}' for i in range(1, 7)))
            print(f'log {fn}')
        n.destroy_node(); rclpy.shutdown()
    sys.exit(rc)


if __name__ == '__main__':
    main()
