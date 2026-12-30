import json
import math
import time

import rclpy
from rclpy.node import Node
from std_msgs.msg import String

# Measured Phase 1 T4 GPU chunk-generation latencies (ms)
POLICY_LATENCY_MS = {
    'act': 9.8,
    'smolvla': 608.1,
}


class PolicyNode(Node):
    def __init__(self):
        super().__init__('policy_node')
        self.declare_parameter('policy', 'smolvla')
        self.declare_parameter('net_delay_ms', 0.0)
        self.policy = self.get_parameter('policy').value
        self.net_delay_ms = float(self.get_parameter('net_delay_ms').value)
        self.infer_ms = POLICY_LATENCY_MS.get(self.policy, 608.1)
        self.total_ms = self.infer_ms + self.net_delay_ms
        self.dt = 1.0 / 30.0
        self.chunk_id = 0

        self.sub = self.create_subscription(String, '/robot/obs', self.obs_cb, 10)
        self.pub = self.create_publisher(String, '/policy/action_chunk', 10)
        self.get_logger().info(
            f'PolicyNode ready | policy={self.policy} | infer={self.infer_ms} ms + net_delay={self.net_delay_ms} ms = {self.total_ms} ms'
        )

    def target_pos(self, t):
        return 0.6 * math.sin(1.1 * t) + 0.25 * math.sin(2.4 * t)

    def obs_cb(self, msg: String):
        obs = json.loads(msg.data)
        t0 = obs['t']
        k = obs['chunk_size']

        # Simulate measured GPU forward pass + wireless round-trip delay
        time.sleep(self.total_ms / 1000.0)

        # Predict k future actions starting from observation timestamp t0
        actions = [self.target_pos(t0 + i * self.dt) for i in range(k)]
        self.chunk_id += 1

        out = {
            'chunk_id': self.chunk_id,
            'obs_wall': obs['obs_wall'],
            'actions': actions,
        }
        m = String()
        m.data = json.dumps(out)
        self.pub.publish(m)


def main(args=None):
    rclpy.init(args=args)
    node = PolicyNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
