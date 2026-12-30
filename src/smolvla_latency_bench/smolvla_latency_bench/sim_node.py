import csv
import json
import math
import os
import time
from collections import deque

import rclpy
from rclpy.node import Node
from std_msgs.msg import String


class SimNode(Node):
    def __init__(self):
        super().__init__('sim_node')
        self.declare_parameter('policy', 'smolvla')
        self.declare_parameter('chunk_size', 50)
        self.declare_parameter('delay_label_ms', 0)
        self.declare_parameter('duration_s', 12.0)
        self.declare_parameter('out_csv', os.path.expanduser('~/ros2_ws/results/run.csv'))

        self.policy = self.get_parameter('policy').value
        self.chunk_size = int(self.get_parameter('chunk_size').value)
        self.delay_label_ms = int(self.get_parameter('delay_label_ms').value)
        self.duration_s = float(self.get_parameter('duration_s').value)
        self.out_csv = self.get_parameter('out_csv').value

        self.dt = 1.0 / 30.0  # 30 Hz control loop
        self.t = 0.0
        self.step = 0
        self.in_flight = False
        self.last_obs_sent = 0.0
        self.last_rtt_ms = 0.0
        self.chunk_id = 0
        self.queue = deque()
        self.prev_action = 0.0
        self.underruns = 0
        self.rows = []

        self.obs_pub = self.create_publisher(String, '/robot/obs', 10)
        self.chunk_sub = self.create_subscription(String, '/policy/action_chunk', self.chunk_cb, 10)
        self.timer = self.create_timer(self.dt, self.control_tick)

        self.start_wall = time.perf_counter()
        self.get_logger().info(
            f'SimNode started | policy={self.policy} | chunk_size={self.chunk_size} | net_delay={self.delay_label_ms}ms'
        )

    def target_pos(self, t):
        # Smooth multi-frequency 1D target proxy for a 6-DOF end-effector trajectory
        return 0.6 * math.sin(1.1 * t) + 0.25 * math.sin(2.4 * t)

    def chunk_cb(self, msg: String):
        data = json.loads(msg.data)
        rtt_ms = (time.perf_counter() - data['obs_wall']) * 1000.0
        self.last_rtt_ms = rtt_ms
        self.chunk_id = data['chunk_id']
        self.queue = deque(data['actions'])
        self.in_flight = False

    def control_tick(self):
        now_wall = time.perf_counter()
        elapsed = now_wall - self.start_wall
        if elapsed >= self.duration_s:
            self.finish()
            return

        # Request a fresh chunk asynchronously when buffer runs low (or empty)
        refill_threshold = max(5, int(self.chunk_size * 0.5))
        if not self.in_flight and len(self.queue) <= refill_threshold:
            obs = {
                'step': self.step,
                't': self.t,
                'obs_wall': now_wall,
                'state': self.target_pos(self.t),
                'chunk_size': self.chunk_size,
            }
            m = String()
            m.data = json.dumps(obs)
            self.obs_pub.publish(m)
            self.in_flight = True
            self.last_obs_sent = now_wall

        # Pop next action from chunk queue (or hold last action on underrun)
        if self.queue:
            action = self.queue.popleft()
            underrun = 0
        else:
            action = self.prev_action
            underrun = 1
            self.underruns += 1

        target = self.target_pos(self.t)
        error = abs(target - action)
        jerk = abs(action - self.prev_action) / self.dt
        self.prev_action = action

        self.rows.append([
            self.policy, self.delay_label_ms, self.chunk_size, self.step,
            round(self.t, 4), round(target, 5), round(action, 5),
            round(error, 5), round(jerk, 4), round(self.last_rtt_ms, 2),
            len(self.queue), underrun, self.chunk_id
        ])

        self.t += self.dt
        self.step += 1

    def finish(self):
        os.makedirs(os.path.dirname(self.out_csv), exist_ok=True)
        write_header = not os.path.exists(self.out_csv)
        with open(self.out_csv, 'a', newline='') as f:
            w = csv.writer(f)
            if write_header:
                w.writerow([
                    'policy', 'delay_ms', 'chunk_size', 'step', 't',
                    'target', 'action', 'error', 'jerk', 'rtt_ms',
                    'queue_len', 'underrun', 'chunk_id'
                ])
            w.writerows(self.rows)

        mean_err = sum(r[7] for r in self.rows) / max(1, len(self.rows))
        self.get_logger().info(
            f'Done | steps={len(self.rows)} | mean_err={mean_err:.4f} | underruns={self.underruns} | saved={self.out_csv}'
        )
        self.timer.cancel()
        raise SystemExit(0)


def main(args=None):
    rclpy.init(args=args)
    node = SimNode()
    try:
        rclpy.spin(node)
    except SystemExit:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
