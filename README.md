# ROS 2 SmolVLA vs. ACT Latency Benchmark

A closed-loop ROS 2 benchmark measuring how **VLA inference latency** and **wireless network delay** affect a 30 Hz robot control loop. Real chunk-generation latencies measured on an NVIDIA T4 GPU (`lerobot 0.7.2`) are injected into a publisher/subscriber ROS 2 simulation across an 8-condition sweep (`0 / 50 / 150 / 300 ms` round-trip network delay).

## 1. System Architecture

```text
[sim_node.py @ 30 Hz] ── /robot/obs (JSON) ──▶ [policy_node.py]
         ▲                                       ├─ sleeps (T4 GPU infer_ms + net_delay_ms)
         └──── /policy/action_chunk (k=50) ──────┘
