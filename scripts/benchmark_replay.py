#!/usr/bin/env python3
"""Replay a recorded bag through rfid_amcl and measure localization quality.

For every initial-pose error it starts the filter, plays the bag with
--clock, sends /initialpose (truth + error) while the robot is still
standing, collects /odom/filtered and /p3d_ground_truth, then prints:

  conv_t / conv_d  time and distance travelled until the position error
                   stays below CONV_TH for the rest of the run
  rmse_pos/yaw     RMSE after convergence (whole run if it never converges)
  jump_max/p99     largest step of the published pose beyond the true
                   motion between two consecutive outputs (jumps)
  still_std        position std of the output while the robot stands still
                   (no translation and no rotation)
  n_part           particle count range, read from the node log

Usage (inside the container, workspace sourced):
    python3 benchmark_replay.py /home/ros/ws/bags/clean_01 \
        --errors 0 0.5 1.0 2.0 --rate 2.0 --out /home/ros/ws/bags/results/run
"""
import argparse
import bisect
import json
import math
import os
import re
import signal
import subprocess
import threading
import time

import numpy as np
import rclpy
from geometry_msgs.msg import PoseWithCovarianceStamped
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rclpy.parameter import Parameter

CONV_TH = 0.25          # m
INIT_AFTER = 2.0        # s of bag time before sending /initialpose
ERR_DIR = math.radians(30.0)
YAW_ERR = 0.1           # rad, applied when the position error is > 0
STILL_SPEED = 0.005     # m/s
STILL_TURN = 0.01       # rad/s
STILL_MIN = 3.0         # s


def yaw_of(q):
    return math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))


def wrap(a):
    return (a + np.pi) % (2 * np.pi) - np.pi


class Collector(Node):
    def __init__(self, error, sigma_xy=0.5, sigma_yaw=0.2618):
        super().__init__('rfid_amcl_benchmark',
                         parameter_overrides=[Parameter('use_sim_time', value=True)])
        self.error = error
        self.sigma_xy = sigma_xy
        self.sigma_yaw = sigma_yaw
        self.truth = []     # (t, x, y, yaw)
        self.est = []       # (t, x, y, yaw)
        self.t0 = None
        self.init_sent = None
        self.pub = self.create_publisher(PoseWithCovarianceStamped, '/initialpose', 10)
        self.create_subscription(Odometry, '/p3d_ground_truth', self.on_truth, 100)
        self.create_subscription(Odometry, '/odom/filtered', self.on_est, 100)

    @staticmethod
    def stamp(msg):
        return msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9

    def on_truth(self, msg):
        t = self.stamp(msg)
        p = msg.pose.pose
        self.truth.append((t, p.position.x, p.position.y, yaw_of(p.orientation)))
        if self.t0 is None:
            self.t0 = t
        if self.init_sent is None and t - self.t0 > INIT_AFTER:
            self.send_initial_pose(msg)
            self.init_sent = t

    def on_est(self, msg):
        p = msg.pose.pose
        self.est.append((self.stamp(msg), p.position.x, p.position.y, yaw_of(p.orientation)))

    def send_initial_pose(self, truth_msg):
        m = PoseWithCovarianceStamped()
        m.header.frame_id = 'map'
        m.header.stamp = truth_msg.header.stamp
        p = truth_msg.pose.pose
        yaw = yaw_of(p.orientation) + (YAW_ERR if self.error > 0 else 0.0)
        m.pose.pose.position.x = p.position.x + self.error * math.cos(ERR_DIR)
        m.pose.pose.position.y = p.position.y + self.error * math.sin(ERR_DIR)
        m.pose.pose.orientation.z = math.sin(yaw / 2)
        m.pose.pose.orientation.w = math.cos(yaw / 2)
        # Default: RViz "2D Pose Estimate" covariance (0.5 m, 0.26 rad)
        m.pose.covariance[0] = self.sigma_xy ** 2
        m.pose.covariance[7] = self.sigma_xy ** 2
        m.pose.covariance[35] = self.sigma_yaw ** 2
        self.pub.publish(m)


def interp_truth(truth, t):
    ts = [x[0] for x in truth]
    i = bisect.bisect_left(ts, t)
    if i <= 0:
        return truth[0][1:]
    if i >= len(truth):
        return truth[-1][1:]
    a, b = truth[i - 1], truth[i]
    f = (t - a[0]) / max(b[0] - a[0], 1e-9)
    yaw = a[3] + f * wrap(b[3] - a[3])
    return (a[1] + f * (b[1] - a[1]), a[2] + f * (b[2] - a[2]), yaw)


def metrics(truth, est, t_init, log_text):
    est = [e for e in est if e[0] > t_init + 0.2]
    if len(est) < 10:
        return {'error': 'no output'}
    e = np.array(est)
    g = np.array([interp_truth(truth, t) for t in e[:, 0]])
    pos_err = np.hypot(e[:, 1] - g[:, 0], e[:, 2] - g[:, 1])
    yaw_err = np.abs(wrap(e[:, 3] - g[:, 2]))

    tr = np.array(truth)
    seg = np.hypot(np.diff(tr[:, 1]), np.diff(tr[:, 2]))
    arc = np.concatenate([[0.0], np.cumsum(seg)])
    arc_at = np.interp(e[:, 0], tr[:, 0], arc) - np.interp(t_init, tr[:, 0], arc)

    bad = np.where(pos_err >= CONV_TH)[0]
    if len(bad) == 0:
        k = 0
    elif bad[-1] + 1 < len(pos_err):
        k = bad[-1] + 1
    else:
        k = None
    conv = slice(k, None) if k is not None else slice(None)

    step_est = np.diff(e[:, 1:3], axis=0)
    step_true = np.diff(g[:, 0:2], axis=0)
    jump = np.hypot(*(step_est - step_true).T)

    dt_tr = np.maximum(np.diff(tr[:, 0]), 1e-6)
    speed = np.concatenate([[0.0], seg / dt_tr])
    turn = np.concatenate([[0.0], np.abs(wrap(np.diff(tr[:, 3]))) / dt_tr])
    still_std = 0.0
    still_range = 0.0
    start = None
    for i in range(len(tr)):
        moving = speed[i] > STILL_SPEED or turn[i] > STILL_TURN
        if not moving and start is None:
            start = tr[i, 0]
        if (moving or i == len(tr) - 1) and start is not None:
            end = tr[i, 0]
            if end - start > STILL_MIN:
                sel = (e[:, 0] > start + 0.5) & (e[:, 0] < end - 0.5)
                if sel.sum() > 3:
                    still_std = max(still_std, float(np.sqrt(e[sel, 1].var() + e[sel, 2].var())))
                    still_range = max(still_range, float(np.hypot(np.ptp(e[sel, 1]), np.ptp(e[sel, 2]))))
            start = None

    counts = [int(x) for x in re.findall(r'N=(\d+)', log_text)]
    return {
        'conv_t': None if k is None else round(float(e[k, 0] - t_init), 2),
        'conv_d': None if k is None else round(float(arc_at[k]), 2),
        'rmse_pos': round(float(np.sqrt(np.mean(pos_err[conv] ** 2))), 3),
        'rmse_yaw_deg': round(float(np.degrees(np.sqrt(np.mean(yaw_err[conv] ** 2)))), 2),
        'final_err': round(float(pos_err[-20:].mean()), 3),
        'jump_max': round(float(jump.max()), 3),
        'jump_p99': round(float(np.percentile(jump, 99)), 3),
        'still_std': round(still_std, 4),
        'still_range': round(still_range, 4),
        'n_part': [min(counts), max(counts)] if counts else None,
        'series': {'t': (e[:, 0] - t_init).tolist(), 'pos_err': pos_err.tolist(),
                   'yaw_err': yaw_err.tolist(), 'arc': arc_at.tolist(),
                   'est_xyyaw': e[:, 1:].tolist(), 'truth_xyyaw': g.tolist()},
    }


def run_once(args, error):
    log_path = f'{args.out}_err{error}.log'
    node_cmd = ['ros2', 'run', 'rfid_amcl_node', 'rfid_amcl_node', '--ros-args',
                '--params-file', args.params, '-p', 'use_sim_time:=true',
                '-p', 'debug:=false', '-p', 'pub_odom_filtered:=true']
    for p in args.param:
        node_cmd += ['-p', p]
    log = open(log_path, 'w')
    node = subprocess.Popen(node_cmd, stdout=log, stderr=subprocess.STDOUT,
                            start_new_session=True)
    time.sleep(2.0)

    rclpy.init()
    col = Collector(error, args.init_sigma_xy, args.init_sigma_yaw)
    spin = threading.Thread(target=rclpy.spin, args=(col,), daemon=True)
    spin.start()
    time.sleep(1.0)
    play = subprocess.Popen(['ros2', 'bag', 'play', args.bag, '--clock', '100',
                             '--rate', str(args.rate)],
                            stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL,
                            start_new_session=True)
    play.wait()
    time.sleep(1.0)
    os.killpg(node.pid, signal.SIGINT)
    try:
        node.wait(timeout=10)
    except subprocess.TimeoutExpired:
        os.killpg(node.pid, signal.SIGKILL)
    log.close()
    truth, est, t_init = list(col.truth), list(col.est), col.init_sent
    col.destroy_node()
    rclpy.shutdown()
    if t_init is None:
        return {'error': 'initial pose never sent'}
    return metrics(truth, est, t_init, open(log_path).read())


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('bag')
    ap.add_argument('--errors', type=float, nargs='+', default=[0.0, 0.5, 1.0, 2.0])
    ap.add_argument('--rate', type=float, default=2.0)
    ap.add_argument('--params', default=os.path.join(
        os.path.dirname(os.path.abspath(__file__)), '..', 'params',
        'rfid_localization_params.yaml'))
    ap.add_argument('--param', action='append', default=[],
                    help='extra node parameter, e.g. --param random_seed:=1')
    ap.add_argument('--out', default='/tmp/rfid_amcl_bench')
    ap.add_argument('--init-sigma-xy', type=float, default=0.5,
                    help='std dev sent in the /initialpose covariance (RViz: 0.5)')
    ap.add_argument('--init-sigma-yaw', type=float, default=0.2618,
                    help='yaw std dev sent in /initialpose (RViz: 0.26)')
    ap.add_argument('--plot', action='store_true')
    args = ap.parse_args()
    os.makedirs(os.path.dirname(os.path.abspath(args.out)), exist_ok=True)

    results = {}
    for err in args.errors:
        r = run_once(args, err)
        results[err] = r
        short = {k: v for k, v in r.items() if k != 'series'}
        print(f'initial error {err:4.1f} m: {short}', flush=True)

    with open(args.out + '.json', 'w') as f:
        json.dump({str(k): v for k, v in results.items()}, f)

    if args.plot:
        import matplotlib
        matplotlib.use('Agg')
        import matplotlib.pyplot as plt
        fig, ax = plt.subplots(2, 1, figsize=(10, 7), sharex=True)
        for err, r in results.items():
            if 'series' not in r:
                continue
            s = r['series']
            ax[0].plot(s['t'], s['pos_err'], label=f'{err} m')
            ax[1].plot(s['t'], np.degrees(s['yaw_err']), label=f'{err} m')
        ax[0].set_ylabel('errore posizione [m]')
        ax[1].set_ylabel('errore yaw [deg]')
        ax[1].set_xlabel('tempo da /initialpose [s]')
        ax[0].axhline(CONV_TH, color='grey', ls='--', lw=0.8)
        ax[0].legend(title='errore iniziale')
        fig.tight_layout()
        fig.savefig(args.out + '.png', dpi=110)


if __name__ == '__main__':
    main()
