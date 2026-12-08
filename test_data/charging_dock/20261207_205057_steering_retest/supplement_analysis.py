"""Read the completed trace and quantify this retest; no ROS interaction."""
import json
import math
from collections import defaultdict
from pathlib import Path

import numpy as np

root = Path(__file__).resolve().parent
analysis = json.loads((root / 'analysis.json').read_text())
summary = json.loads((root / 'motion_summary.json').read_text())
data = defaultdict(list)
for line in (root / 'motion_trace.jsonl').open():
    row = json.loads(line)
    if row['topic'] != '/laser/scan_back':
        data[row['topic']].append(row)


def yaw(pose):
    q = pose['orientation']
    return math.atan2(2 * (q['w'] * q['z'] + q['x'] * q['y']),
                      1 - 2 * (q['y'] ** 2 + q['z'] ** 2))


def stats(values):
    a = np.asarray(values, dtype=float)
    return {'count': len(a), 'min': float(a.min()), 'max': float(a.max()),
            'mean': float(a.mean()), 'std': float(a.std())}


start, lock = analysis['start_t'], analysis['lock_t']
initial = [r['message']['pose'] for r in data['/charging_dock/observation']
           if r['message']['valid'] and start - 1 <= r['t'] < start]
angle_term = [p['position']['x'] * math.sin(yaw(p)) for p in initial]
position_term = [-p['position']['y'] * math.cos(yaw(p)) for p in initial]
odom = data['/charging_dock/local_odom']
initial_odom = min(odom, key=lambda r: abs(r['t'] - start))
initial_yaw = yaw(initial_odom['message']['pose']['pose'])
moving_odom = [r for r in odom if start <= r['t'] < lock]
body_angles = [math.degrees(math.atan2(math.sin(yaw(r['message']['pose']['pose']) - initial_yaw),
                                     math.cos(yaw(r['message']['pose']['pose']) - initial_yaw)))
               for r in moving_odom]
transitions = summary['transitions']
docking = next(r['t'] for r in transitions if r['topic'] == '/standalone_docking/state'
               and r['state'].startswith('DOCKING'))
docked = next(r['t'] for r in transitions if r['topic'] == '/standalone_docking/state'
              and r['state'].startswith('DOCKED'))
holds = []
active_hold = None
last_phase = None
for row in transitions:
    if row['topic'] != '/charging_dock/state':
        continue
    phase = row['state'].split()[0]
    if phase == 'OBSTACLE_HOLD' and last_phase != 'OBSTACLE_HOLD':
        active_hold = row['t']
    if phase != 'OBSTACLE_HOLD' and last_phase == 'OBSTACLE_HOLD':
        holds.append({'start_t': active_hold, 'end_t': row['t'],
                      'duration_s': row['t'] - active_hold, 'resume_state': row['state']})
    last_phase = phase
result = {
    'docking_to_docked_seconds': docked - docking,
    'approach_to_docked_seconds': docked - start,
    'prelock_seconds': lock - start,
    'locked_to_docked_seconds': docked - lock,
    'initial_lateral_projection': {
        'formula': 'e_y = dock_x * sin(dock_yaw) - dock_y * cos(dock_yaw); zero receiver/target y offsets',
        'angle_term_m': stats(angle_term),
        'position_term_m': stats(position_term),
        'total_m': stats([a + b for a, b in zip(angle_term, position_term)]),
        'note': 'Projection of pre-motion published observations, not independent physical alignment truth.'},
    'prelock_body_yaw_change_deg': stats(body_angles),
    'obstacle_holds': holds,
    'feedback_counts_match_bag': summary['counts']['/charging_dock/dock/_action/feedback'] ==
        json.loads((root / 'recording_integrity.json').read_text())['topics']['/charging_dock/dock/_action/feedback'],
}


def wrap(angle):
    return math.atan2(math.sin(angle), math.cos(angle))


def compose(parent, child):
    x, y, a = parent
    u, v, b = child
    return (x + math.cos(a) * u - math.sin(a) * v,
            y + math.sin(a) * u + math.cos(a) * v, wrap(a + b))


def inverse(pose):
    x, y, a = pose
    return (-math.cos(a) * x - math.sin(a) * y,
            math.sin(a) * x - math.cos(a) * y, -a)


def source_time(message):
    stamp = message['header']['stamp']
    return stamp['sec'] + stamp['nanosec'] / 1e9


def pose_values(pose):
    return (pose['position']['x'], pose['position']['y'], yaw(pose))


feedback = data['/charging_dock/dock/_action/feedback']
local_target_samples = []
for row in feedback:
    if not lock <= row['t'] < lock + .2:
        continue
    f = row['message']['feedback']
    current = min(odom, key=lambda o: abs(o['t'] - row['t']))
    error = (f['longitudinal_error'], f['lateral_error'], f['yaw_error'])
    local_target_samples.append(compose(
        compose(pose_values(current['message']['pose']['pose']), inverse(error)),
        (-.46, 0., 0.)))
target = np.mean(local_target_samples, axis=0)
odom_source_times = np.array([source_time(r['message']) for r in odom])
odom_positions = np.array([pose_values(r['message']['pose']['pose']) for r in odom])
odom_positions[:, 2] = np.unwrap(odom_positions[:, 2])
divergence = []
for row in data['/charging_dock/observation']:
    m = row['message']
    if row['t'] < lock or not m['valid']:
        continue
    stamp = source_time(m)
    if not odom_source_times[0] <= stamp <= odom_source_times[-1]:
        continue
    local_base = tuple(np.interp(stamp, odom_source_times, odom_positions[:, i])
                       for i in range(3))
    live = pose_values(m['pose'])
    predicted = compose(inverse(local_base), target)
    delta = compose(inverse(target), compose(local_base, live))
    live_error = inverse(compose(live, (.46, 0., 0.)))
    predicted_error = inverse(compose(predicted, (.46, 0., 0.)))
    divergence.append({
        't': row['t'], 'source_ros_time': stamp,
        'distance_m': -live[0], 'quality': m['quality'],
        'live_dock_y_m': live[1], 'predicted_dock_y_m': predicted[1],
        'live_dock_yaw_deg': math.degrees(live[2]),
        'predicted_dock_yaw_deg': math.degrees(predicted[2]),
        'local_dock_delta_x_m': delta[0], 'local_dock_delta_y_m': delta[1],
        'local_dock_delta_yaw_deg': math.degrees(delta[2]),
        'live_receiver_lateral_error_m': live_error[1],
        'predicted_receiver_lateral_error_m': predicted_error[1],
    })
static_imu = [r['message']['angular_velocity']['z'] for r in data['/imu']
              if 15 <= r['t'] < start - 2]
result['static_imu_z_deg_per_second'] = stats(np.degrees(static_imu))
result['static_bias_times_locked_duration_deg'] = float(
    np.degrees(np.mean(static_imu)) * (docked - lock))
static_ecu = [r['message'] for r in data['/ecu'] if 15 <= r['t'] < start - 2]
static_vehicle = [r['message'] for r in data['/vehicle_status']
                  if 15 <= r['t'] < start - 2]
result['static_imu_window'] = {
    'start_t': 15, 'end_t': start - 2,
    'ecu': len(static_ecu), 'nonzero_ecu': sum(bool(m['motor']) for m in static_ecu),
    'vehicle': len(static_vehicle),
    'main_nonzero': sum(bool(m['cur_speed']) for m in static_vehicle)}
result['static_bias_times_last_complete_scan_since_lock_deg'] = float(
    np.degrees(np.mean(static_imu)) * (divergence[-1]['t'] - lock))
result['lock_to_live_divergence'] = {
    'locked_dock_local_pose_reconstructed': target.tolist(),
    'reconstruction_std': np.std(local_target_samples, axis=0).tolist(),
    'sample_count': len(divergence),
    'last_complete_scan': divergence[-1],
    'local_dock_delta_y_m': stats([r['local_dock_delta_y_m'] for r in divergence]),
    'local_dock_delta_yaw_deg': stats([r['local_dock_delta_yaw_deg'] for r in divergence]),
    'note': 'Locked target reconstructed from initial locked feedback and nearest received odometry. Subsequent observations use odometry interpolated at scan source timestamps. Disagreement combines odometry, perception and calibration errors; neither estimate is independent ground truth.',
}
(root / 'locked_observation_divergence.json').write_text(json.dumps(divergence, indent=2))
(root / 'supplement_analysis.json').write_text(json.dumps(result, indent=2))
print(json.dumps(result, indent=2))

import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
fig, axes = plt.subplots(3, 1, figsize=(12, 8), sharex=True)
times = [r['t'] - lock for r in divergence]
axes[0].plot(times, [100 * r['live_dock_y_m'] for r in divergence], label='Live lidar dock center y')
axes[0].plot(times, [100 * r['predicted_dock_y_m'] for r in divergence], label='Locked target + odometry')
axes[0].set_ylabel('Dock center y (cm)')
axes[1].plot(times, [r['live_dock_yaw_deg'] for r in divergence], label='Live lidar dock normal')
axes[1].plot(times, [r['predicted_dock_yaw_deg'] for r in divergence], label='Locked target + odometry')
axes[1].set_ylabel('Dock normal (deg)')
axes[2].plot(times, [100 * r['live_receiver_lateral_error_m'] for r in divergence], label='Live receiver-frame error')
axes[2].plot(times, [100 * r['predicted_receiver_lateral_error_m'] for r in divergence], label='Locked receiver-frame error')
axes[2].set_ylabel('Receiver lateral (cm)')
axes[2].set_xlabel('Seconds since target lock; curves end at last complete scan')
for ax in axes:
    ax.grid(alpha=.25)
    ax.legend(loc='best')
fig.suptitle('20:53 retest: live lidar and locked-target estimates diverge\nSource-time odometry alignment; no independent physical pose truth')
fig.tight_layout()
fig.savefig(root / 'locked_observation_divergence.png', dpi=150)
