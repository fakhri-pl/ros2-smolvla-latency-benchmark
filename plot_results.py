import csv
import os
from collections import defaultdict
import matplotlib.pyplot as plt

csv_path = os.path.expanduser('~/ros2_ws/results/run.csv')
out_dir = os.path.expanduser('~/ros2_ws/results')

# Aggregate metrics by (policy, delay_ms)
grouped = defaultdict(list)
with open(csv_path) as f:
    for row in csv.DictReader(f):
        grouped[(row['policy'], int(row['delay_ms']))].append(row)

delays = [0, 50, 150, 300]
metrics = {}
for p in ['act', 'smolvla']:
    metrics[p] = {
        'err': [],
        'underruns': [],
        'jerk': [],
    }
    for d in delays:
        rows = grouped[(p, d)]
        metrics[p]['err'].append(sum(float(r['error']) for r in rows) / len(rows))
        metrics[p]['underruns'].append(sum(int(r['underrun']) for r in rows))
        metrics[p]['jerk'].append(sum(float(r['jerk']) for r in rows) / len(rows))

# Plot 1: Mean Tracking Error & Underruns vs. Network Latency
fig, (ax1, ax2) = plt.subplots(1, 2, figsize=(11, 4.5))

ax1.plot(delays, metrics['act']['err'], 'o-', linewidth=2, markersize=7, label='ACT (9.8 ms GPU)')
ax1.plot(delays, metrics['smolvla']['err'], 's-', linewidth=2, markersize=7, label='SmolVLA (608.1 ms GPU)')
ax1.set_title('Mean Tracking Error vs. Wireless Delay')
ax1.set_xlabel('Injected Network Delay (ms)')
ax1.set_ylabel('Mean Absolute Error (rad)')
ax1.set_xticks(delays)
ax1.grid(True, alpha=0.3)
ax1.legend()

ax2.plot(delays, metrics['act']['underruns'], 'o-', linewidth=2, markersize=7, label='ACT (9.8 ms GPU)')
ax2.plot(delays, metrics['smolvla']['underruns'], 's-', linewidth=2, markersize=7, label='SmolVLA (608.1 ms GPU)')
ax2.set_title('Buffer Underruns vs. Wireless Delay')
ax2.set_xlabel('Injected Network Delay (ms)')
ax2.set_ylabel('Underrun Ticks (out of ~359 @ 30 Hz)')
ax2.set_xticks(delays)
ax2.grid(True, alpha=0.3)
ax2.legend()

plt.tight_layout()
plt.savefig(os.path.join(out_dir, 'latency_vs_error_and_underruns.png'), dpi=160)
plt.close()

# Plot 2: Action Smoothness / Target Tracking @ 150ms Delay
fig, ax = plt.subplots(figsize=(10, 4.2))
for p, label, style in [
    ('act', 'ACT (9.8 ms GPU + 150 ms net)', '-'),
    ('smolvla', 'SmolVLA (608.1 ms GPU + 150 ms net)', '--'),
]:
    rows = grouped[(p, 150)]
    t = [float(r['t']) for r in rows]
    action = [float(r['action']) for r in rows]
    if p == 'act':
        target = [float(r['target']) for r in rows]
        ax.plot(t, target, 'k:', linewidth=1.8, alpha=0.7, label='Target Trajectory')
    ax.plot(t, action, style, linewidth=1.8, label=label)

ax.set_title('Closed-Loop Action Tracking at 150 ms Wireless Delay (30 Hz)')
ax.set_xlabel('Time (s)')
ax.set_ylabel('Joint Command / Position (rad)')
ax.grid(True, alpha=0.3)
ax.legend()
plt.tight_layout()
plt.savefig(os.path.join(out_dir, 'tracking_smoothness_150ms.png'), dpi=160)
plt.close()

print('Saved plots to:', out_dir)