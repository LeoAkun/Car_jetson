"""Offline diagnosis of this recorded run; never imports ROS or sends commands."""
from pathlib import Path
from collections import defaultdict
import json
import math
import numpy as np

ROOT = Path(__file__).resolve().parent
data = defaultdict(list)
for line in (ROOT / 'motion_trace.jsonl').open():
    try:
        row = json.loads(line)
    except ValueError:
        continue
    if row['topic'] != '/laser/scan_back':
        data[row['topic']].append(row)


def stamp(msg):
    s = msg['header']['stamp']
    return s['sec'] + s['nanosec'] / 1e9


def yaw(pose):
    q = pose['orientation']
    return math.atan2(2*(q['w']*q['z'] + q['x']*q['y']),
                      1 - 2*(q['y']**2 + q['z']**2))


def wrap(x):
    return math.atan2(math.sin(x), math.cos(x))


def describe(values):
    v = np.asarray(values, dtype=float)
    if not len(v):
        return None
    return dict(n=len(v), min=float(v.min()), mean=float(v.mean()),
                median=float(np.median(v)), max=float(v.max()),
                std=float(v.std()), p95=float(np.percentile(v, 95)))


fb = [(r['t'], r['message']['feedback'])
      for r in data['/charging_dock/dock/_action/feedback']]
state = []
for r in data['/charging_dock/state']:
    value = r['message']['data']
    if not state or state[-1]['value'] != value:
        state.append({'t': r['t'], 'value': value})
start = next(r['t'] for r in state if r['value'].startswith('APPROACH'))
lock = next((r['t'] for r in state if r['value'].startswith('LOCKED_FINAL_APPROACH')), float('inf'))
ecu = [(r['t'], r['message']) for r in data['/ecu']]
obs = [(r['t'], r['message']) for r in data['/charging_dock/observation']
       if r['message']['valid']]
odom = [(r['t'], r['message']) for r in data['/charging_dock/local_odom']]
ot = np.array([stamp(m) for t, m in odom])
oy = np.unwrap([yaw(m['pose']['pose']) for t, m in odom])
initial = [(t,m) for t,m in obs if start-1 <= t < start]
result = {'start_t': start, 'lock_t': lock, 'state_transitions': state,
          'initial_observation': {
              'distance_m': describe([-m['pose']['position']['x'] for t,m in initial]),
              'raw_y_cm': describe([100*m['pose']['position']['y'] for t,m in initial]),
              'yaw_deg': describe([math.degrees(yaw(m['pose'])) for t,m in initial])},
          'intervals': []}
for lo,hi in [(start,start+15),(start+15,start+30),(start+30,start+45),(start+45,lock),(lock,lock+30)]:
    ee = [(t,m) for t,m in ecu if lo<=t<hi and m['motor']>0]
    oo = [(t,m) for t,m in obs if lo<=t<hi]
    ff = [(t,m) for t,m in fb if lo<=t<hi]
    if not ee:
        continue
    steers = [m['steer'] for t,m in ee]
    signs = [int(np.sign(s)) for s in steers if abs(s)>1]
    result['intervals'].append({
        'from_start_s': [lo-start,hi-start],
        'steer_deg': describe(steers),
        'saturated_pct': 100*sum(abs(s)>7.99 for s in steers)/len(steers),
        'sign_changes_above_1deg': sum(a!=b for a,b in zip(signs, signs[1:])),
        'distance_m': describe([-m['pose']['position']['x'] for t,m in oo]),
        'raw_y_cm': describe([100*m['pose']['position']['y'] for t,m in oo]),
        'observation_yaw_deg': describe([math.degrees(yaw(m['pose'])) for t,m in oo]),
        'control_lateral_error_cm': describe([100*m['lateral_error'] for t,m in ff]),
        'control_yaw_error_deg': describe([math.degrees(m['yaw_error']) for t,m in ff]),
    })

# Reconstruct the exact curvature calculation from published final-target
# error. Moving the goal along dock x from 0.46m to 1.10m subtracts 0.64m
# from the inverse-goal x; lateral and yaw coordinates remain identical.
cmd = [(r['t'], r['message']) for r in data['/cmd_vel_dock']]
ct = np.array([t for t,m in cmd])
recon = []
for t,m in fb:
    if not (start<=t<lock and m['state'] in ('APPROACH','FINAL_APPROACH')):
        continue
    x,y,a = m['longitudinal_error'], m['lateral_error'], m['yaw_error']
    distance = math.cos(a)*(x+.46) + math.sin(a)*y
    virtual = distance > 1.15
    px = max(x-.64 if virtual else x,.01)
    slope = math.tan(a)
    k = (4*slope/px - 6*y/px**2)/(1+slope*slope)**1.5
    k = float(np.clip(k,-math.tan(math.radians(8))/.5,math.tan(math.radians(8))/.5))
    expected = math.degrees(math.atan(.5*k))
    j = int(np.argmin(abs(ct-t)))
    actual = cmd[j][1]
    if abs(ct[j]-t)>.025 or actual['linear']['x']>=-.001:
        continue
    measured = math.degrees(math.atan(.5*actual['angular']['z']/actual['linear']['x']))
    recon.append(dict(t=t, virtual=virtual, path_x=px, predicted_deg=expected,
                      commanded_deg=measured, difference_deg=measured-expected,
                      y_error_cm=100*y,yaw_error_deg=math.degrees(a)))
result['curvature_reconstruction'] = {
    'count':len(recon),
    'abs_error_deg':describe([abs(r['difference_deg']) for r in recon]),
    'virtual_path_x_m':describe([r['path_x'] for r in recon if r['virtual']]),
    'examples':recon[::max(1,len(recon)//12)],
}
local = []
for t,m in obs:
    if not start<=t<lock:
        continue
    s=stamp(m)
    if ot[0]<=s<=ot[-1]:
        body=float(np.interp(s,ot,oy))
        local.append((s,wrap(body+yaw(m['pose'])),body))
dtarget=[]; dbody=[]
for a,b in zip(local,local[1:]):
    if 0.01<b[0]-a[0]<.06:
        dtarget.append(math.degrees(wrap(b[1]-a[1])))
        dbody.append(math.degrees(wrap(b[2]-a[2])))
result['adjacent_fresh_scan_changes_deg']={
    'target_yaw_in_local_frame_abs':describe(np.abs(dtarget)),
    'imu_integrated_body_yaw_abs':describe(np.abs(dbody)),
    'note':'Target yaw should stay constant for a fixed dock. Local-frame compensation uses recorded IMU/wheel odometry at scan source time; it is not independent truth.'}
result['observation_reason_counts']={}
for r in data['/charging_dock/observation']:
    reason=r['message']['reason']
    result['observation_reason_counts'][reason]=result['observation_reason_counts'].get(reason,0)+1
result['max_measured_steer_deg']=max(abs(r['message']['cur_steer']) for r in data['/vehicle_status'])
result['lock_feedback']=next((m for t,m in fb if m['state']=='LOCKED_FINAL_APPROACH'),None)
result['final_feedback']=fb[-1][1]
result['command_velocity_range_mps']=describe([m['linear']['x'] for t,m in cmd])
# Correlation lag is an observation of this run, not a separately calibrated
# actuator delay. Use the same moving interval at each trial lag.
grid=np.arange(start+12,start+46,.02)
cw=np.array([m['angular']['z'] for t,m in cmd])
rt=np.array([t for t,m in odom])
rw=np.array([m['twist']['twist']['angular']['z'] for t,m in odom])
et=np.array([t for t,m in ecu]); es=np.array([m['steer'] for t,m in ecu])
vt=np.array([r['t'] for r in data['/vehicle_status']])
vs=np.array([r['message']['cur_steer'] for r in data['/vehicle_status']])
result['response_lag_correlation']={
    'note':'Descriptive cross correlation of a moving window, not independent actuator calibration.',
    'window_s_from_start':[12,46],
    'rows':[{'lag_sec':lag,
             'command_omega_vs_later_imu_omega':float(np.corrcoef(np.interp(grid,ct,cw),np.interp(grid+lag,rt,rw))[0,1]),
             'ecu_steer_vs_later_measured_steer':float(np.corrcoef(np.interp(grid,et,es),np.interp(grid+lag,vt,vs))[0,1])}
            for lag in (0,.1,.2,.3,.5,.7,1.,1.5,2.)]}
# Empirical steering response while the live target is still being tracked.
# This is an effective dual-steer relation, not a physical tape measurement of
# wheelbase. VehicleStatus.cur_steer and IMU yaw rate are independently decoded
# feedback, while speed comes from the signed wheel mean used by local odometry.
steer_at_odom=np.interp(rt,vt,vs)
moving=(rt>=start)&(rt<lock)&(np.abs(np.array([m['twist']['twist']['linear']['x'] for t,m in odom]))>.012)&(np.abs(steer_at_odom)>2)&(np.abs(rw)<.1)
model_x=np.array([m['twist']['twist']['linear']['x'] for t,m in odom])[moving]*np.tan(np.radians(steer_at_odom[moving]))
model_y=rw[moving]
beta=float(model_x@model_y/(model_x@model_x))
result['empirical_steering_model']={
    'sample_count':int(moving.sum()),
    'model':'yaw_rate = beta * signed_speed * tan(measured_steer)',
    'beta_per_m':beta,
    'correlation':float(np.corrcoef(model_x,model_y)[0,1]),
    'effective_length_magnitude_m':abs(1/beta),
    'configured_single_ackermann_length_m':.5,
    'measured_to_configured_yaw_gain_magnitude':abs(beta)*.5,
    'note':'Effective response with rear_wheel_flag enabled; not a physical wheelbase measurement. Calibrate both steering signs and speeds before changing production parameters.'}
result['limitations']=['Trace lidar is decimated; complete scans are in the closed bag.',
    'No external pose truth or measured wheel geometry; observations are not mechanical ground truth.',
    'Counterfactual or reconstructed commands are offline calculations and do not change this run.']
(ROOT/'analysis.json').write_text(json.dumps(result,indent=2,ensure_ascii=False))
print(json.dumps(result,indent=2,ensure_ascii=False))

import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
fig,axes=plt.subplots(4,1,figsize=(14,11),sharex=True)
axes[0].plot([t-start for t,m in ecu],[m['steer'] for t,m in ecu],label='ECU command',lw=.8)
vs=data['/vehicle_status']
axes[0].plot([r['t']-start for r in vs],[r['message']['cur_steer'] for r in vs],label='Measured steering',lw=.7,alpha=.7)
axes[0].set_ylabel('Steering (deg)');axes[0].legend(loc='upper right')
axes[1].plot([t-start for t,m in obs],[math.degrees(yaw(m['pose'])) for t,m in obs],label='Lidar face yaw',lw=.8)
axes[1].plot([t-start for t,m in odom],np.degrees(oy-oy[np.argmin(abs(np.array([t for t,m in odom])-start))]),label='IMU integrated body yaw',lw=.8)
axes[1].set_ylabel('Yaw (deg)');axes[1].legend(loc='upper right')
axes[2].plot([t-start for t,m in obs],[100*m['pose']['position']['y'] for t,m in obs],label='Lidar raw dock y',lw=.8)
axes[2].plot([t-start for t,m in fb],[100*m['lateral_error'] for t,m in fb],label='Control lateral error',lw=.8)
axes[2].set_ylabel('Lateral (cm)');axes[2].legend(loc='upper right')
axes[3].plot([t-start for t,m in obs],[-m['pose']['position']['x'] for t,m in obs],label='Lidar distance',lw=.8)
axes[3].plot([t-start for t,m in fb],[m['longitudinal_error']+.46 for t,m in fb],label='Control longitudinal error + 0.46m',lw=.8)
axes[3].axhline(1.15,color='gray',ls=':',label='Virtual target switch threshold')
axes[3].set_ylabel('Distance (m)');axes[3].set_xlabel('Seconds since APPROACH');axes[3].legend(loc='upper right')
for ax in axes:
    ax.set_xlim(-2,max(t for t,m in ecu)-start+1)
    ax.axvline(lock-start,color='green',ls='--',lw=1)
    ax.grid(alpha=.25)
fig.suptitle('2026-12-07 standalone docking: steering diagnosis (green line = target lock)')
fig.tight_layout();fig.savefig(ROOT/'steering_diagnostic.png',dpi=150)
