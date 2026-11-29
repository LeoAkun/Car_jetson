#!/usr/bin/env python3
"""Audit input clocks and compare replay runs without changing sensor stamps."""
import argparse
import collections
import csv
import json
from pathlib import Path
import re
import sqlite3
import struct

import rosbag2_py
from rclpy.serialization import deserialize_message
from rosidl_runtime_py.utilities import get_message

from analyze_profile import describe

BASE_NS = 1795665377000000000


def read(path, topics):
    reader = rosbag2_py.SequentialReader()
    reader.open(rosbag2_py.StorageOptions(uri=str(path), storage_id='sqlite3'),
                rosbag2_py.ConverterOptions('cdr', 'cdr'))
    types = {t.name: get_message(t.type) for t in reader.get_all_topics_and_types()
             if t.name in topics}
    reader.set_filter(rosbag2_py.StorageFilter(topics=list(topics)))
    while reader.has_next():
        topic, data, recorded = reader.read_next()
        yield topic, recorded, deserialize_message(data, types[topic])


def stamp(message):
    return message.header.stamp.sec * 1000000000 + message.header.stamp.nanosec


def relative(value):
    return (value - BASE_NS) * 1e-9


def inputs(path):
    series = collections.defaultdict(list)
    for topic, recorded, msg in read(path, {'/imu', '/rslidar_Pointcloud2', '/vehicle_status'}):
        series[topic].append({'stamp_ns': stamp(msg), 'record_ns': recorded,
                              'speed_kmh': float(msg.cur_speed) if topic == '/vehicle_status' else None})
    result = {}
    for topic, entries in series.items():
        ordered = sorted(e['stamp_ns'] for e in entries)
        result[topic] = {
            'count': len(entries), 'unique': len(set(ordered)),
            'record_minus_header_ms': describe([(e['record_ns'] - e['stamp_ns']) * 1e-6 for e in entries]),
            'header_gap_ms': describe([(b-a)*1e-6 for a,b in zip(ordered, ordered[1:])]),
            'large_gaps': [{'start_sec': relative(a), 'end_sec': relative(b), 'gap_sec': (b-a)*1e-9}
                           for a,b in zip(ordered, ordered[1:]) if b-a > 500000000],
        }
    result['vehicle_145_150'] = {
        'record_minus_header_ms': describe([(e['record_ns']-e['stamp_ns'])*1e-6
            for e in series['/vehicle_status'] if 145 <= relative(e['stamp_ns']) <= 150]),
        'speed_kmh': describe([e['speed_kmh'] for e in series['/vehicle_status']
                              if 147 <= relative(e['stamp_ns']) <= 150]),
    }
    return result, {e['stamp_ns'] for e in series['/rslidar_Pointcloud2']}


def original_gap_evidence(root):
    """Inspect the known onset shards read-only; no cloud payload is rewritten."""
    raw = root.parents[1]/'runs/2026-11-26_11-46-07_manual_publish_monitor/navigation_core_bag'
    rows=[]
    for index in (47,48):
        path=raw/f'navigation_core_bag_{index}.db3'
        if not path.exists():continue
        with sqlite3.connect(f'file:{path}?mode=ro',uri=True) as connection:
            topics=connection.execute("SELECT id,name FROM topics WHERE name IN "
                "('/rslidar_Pointcloud2','/lio_sam/mapping/odometry')").fetchall()
            for tid,name in topics:
                for mid,t,data in connection.execute(
                        'SELECT id,timestamp,substr(data,1,12) FROM messages '
                        'WHERE topic_id=? AND timestamp BETWEEN ? AND ? ORDER BY timestamp',
                        (tid,BASE_NS+145000000000,BASE_NS+154000000000)):
                    # Both messages start with std_msgs/Header. CDR encapsulation
                    # is four bytes; honor the recorded endian flag.
                    endian='<' if data[1]&1 else '>'
                    sec,ns=struct.unpack_from(endian+'iI',data,4)
                    s=sec*1000000000+ns
                    if 146<=relative(s)<=149:
                        rows.append({'shard':index,'message_id':mid,'topic':name,
                                     'stamp_ns':s,'relative_sec':relative(s),
                                     'record_minus_header_ms':(t-s)*1e-6})
    lo=1795665523983384848;hi=1795665525183117867
    return {'source':str(raw),'records':rows,
            'mapping_stamps_inside_cloud_gap': sorted({r['stamp_ns'] for r in rows
                if r['topic']=='/lio_sam/mapping/odometry' and lo<r['stamp_ns']<hi})}


def analyze_run(path, input_stamps):
    stages = collections.defaultdict(list)
    events = {}
    faults = []
    for topic, _, msg in read(path/'output_bag', {
            '/lio_sam/pipeline_timing', '/lio_sam/mapping/correction_event',
            '/lio_sam/localization_fault'}):
        if topic.endswith('pipeline_timing'):
            d = json.loads(msg.data)
            stages[d['stage']].append(d)
        elif topic.endswith('localization_fault'):
            faults.append(msg.data)
        elif 'scan-to-map status=' in msg.reason:
            fields = dict(re.findall(r'(\w+)=([^; ]+)', msg.reason))
            events[stamp(msg)] = {'accepted': msg.accepted, 'fields': fields}
    maps = {d['stamp_ns']: d for d in stages['map_summary']}
    decisions = {d['stamp_ns']: d for d in stages['zero_velocity_decision']}
    image_stamps = {d['stamp_ns'] for d in stages['image_input']}
    feature_stamps = {d['stamp_ns'] for d in stages['feature_summary']}
    complete = stages['map_callback_complete']
    rows = []
    for s,e in sorted(events.items()):
        d=maps.get(s, {}); z=decisions.get(s, {}); f=e['fields']
        rows.append({'stamp_ns': s, 'relative_sec': relative(s), 'accepted': e['accepted'],
                     'status': f.get('status'), 'iterations': f.get('iterations'),
                     'correspondences': f.get('selected_features'),
                     'mean_abs_weighted_residual': f.get('mean_abs_residual'),
                     'correction_translation': f.get('correction_translation'),
                     'optimization_ms': f.get('optimization_elapsed_ms'),
                     'keyframes': d.get('keyframe_count'), 'odom_available': d.get('odom_available'),
                     'zero_velocity': z.get('applied'), 'zero_velocity_reason': z.get('reason'),
                     'vehicle_age_ms': z.get('sample_age_ms')})
    longest={'duration_sec':0, 'count':0}; start=None; count=0
    for row in rows:
        if row['accepted'] or row['status']=='BOOTSTRAP': start=None; count=0; continue
        if start is None: start=row['relative_sec']
        count+=1; duration=row['relative_sec']-start
        if duration>=longest['duration_sec']:
            longest={'start_sec':start,'end_sec':row['relative_sec'],'duration_sec':duration,'count':count}
    with (path/'scan_timeline.csv').open('w') as stream:
        writer=csv.DictWriter(stream, fieldnames=list(rows[0]) if rows else ['stamp_ns'])
        writer.writeheader();writer.writerows(rows)
    result={
        'name': path.name, 'messages': {k:len(v) for k,v in stages.items()},
        'image_received':len(image_stamps), 'input_missing':len(input_stamps-image_stamps),
        'missing_stamps_relative_sec': [relative(s) for s in sorted(input_stamps-image_stamps)],
        'internal_stamp_sets_equal': image_stamps==feature_stamps==set(maps),
        'scan_states':dict(collections.Counter(r['status'] for r in rows)),
        'accepted':sum(r['accepted'] for r in rows), 'longest_rejection':longest,
        'faults':faults,
        'full_callback_ms':describe([d['full_callback_ms'] for d in complete]),
        'frames_publish_ms':describe([d['frames_publish_ms'] for d in complete]),
        'summary_diagnostic_ms':describe([d['summary_diagnostic_ms'] for d in complete]),
        'scan_optimization_ms':describe([d['scan_optimization_ms'] for d in maps.values()]),
        'zero_velocity_reasons':dict(collections.Counter(d['reason'] for d in decisions.values())),
        'zero_velocity_145_150':[d for s,d in sorted(decisions.items()) if 145<=relative(s)<=150],
        'vehicle_arrival_age_ms':describe([(d['ros_now_ns']-d['stamp_ns'])*1e-6
                                          for d in stages['vehicle_input']]),
        'onset_144_151':[r for r in rows if 144<=r['relative_sec']<=151],
        'iteration_trace_146_150':[d for s,d in sorted(maps.items()) if 146<=relative(s)<=150],
    }
    # Same-frame counterfactual: a continued iteration trace can demonstrate
    # that the old stall rule would have stopped before an accepted convergence.
    recovered=[]
    for s,d in maps.items():
        if not events.get(s,{}).get('accepted'):continue
        trace=d.get('iteration_trace',[])
        early=[e for e in trace[:-1] if e['stall_count']>=2 and
               (e['translation_step_m']>=0.0005 or e['rotation_step_deg']>=0.05)]
        if early:
            recovered.append({'stamp_ns':s,'relative_sec':relative(s),
                'would_stop_iteration':early[0]['iteration'],
                'converged_iteration':d['iterations'],'trace':trace})
    result['accepted_after_earlier_stall']=recovered
    with (path/'step123_analysis.json').open('w') as stream:json.dump(result,stream,indent=2)
    return result, image_stamps, rows


def main():
    parser=argparse.ArgumentParser()
    parser.add_argument('runs',nargs='*',type=Path)
    args=parser.parse_args();root=Path(__file__).resolve().parent
    input_result,input_stamps=inputs(root/'input_second_run_256s')
    input_result['original_gap_evidence']=original_gap_evidence(root)
    with (root/'STEP123_INPUT_TIMELINE.json').open('w') as stream:json.dump(input_result,stream,indent=2)
    results=[analyze_run(p,input_stamps) for p in args.runs]
    if len(results)>1:
        pair=[]
        for i in range(1,len(results)):
            a,sa,ra=results[0];b,sb,rb=results[i]
            common=sa&sb
            pair.append({'a':a['name'],'b':b['name'],'common_inputs':len(common),
                         'only_a':len(sa-sb),'only_b':len(sb-sa),
                         'accepted_on_common_a':sum(r['accepted'] for r in ra if r['stamp_ns'] in common),
                         'accepted_on_common_b':sum(r['accepted'] for r in rb if r['stamp_ns'] in common)})
        with (root/'STEP123_COMPARISON.json').open('w') as stream:json.dump(pair,stream,indent=2)
        print(json.dumps(pair,indent=2))
    for r,_,_ in results:
        print(json.dumps({k:r[k] for k in ['name','image_received','input_missing',
            'internal_stamp_sets_equal','scan_states','accepted','longest_rejection',
            'full_callback_ms','zero_velocity_reasons','faults']},indent=2))


if __name__=='__main__':main()
