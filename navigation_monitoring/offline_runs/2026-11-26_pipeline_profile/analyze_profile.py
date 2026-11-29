#!/usr/bin/env python3
import argparse
import collections
import json
import math
import os
import re
import statistics

import rosbag2_py
from rclpy.serialization import deserialize_message
from rosidl_runtime_py.utilities import get_message


def percentile(values, fraction):
    if not values:
        return None
    ordered = sorted(values)
    position = (len(ordered) - 1) * fraction
    lower = int(math.floor(position))
    upper = int(math.ceil(position))
    if lower == upper:
        return ordered[lower]
    return (ordered[lower] * (upper - position) +
            ordered[upper] * (position - lower))


def describe(values):
    if not values:
        return {"count": 0}
    return {
        "count": len(values),
        "min": min(values),
        "median": statistics.median(values),
        "p90": percentile(values, 0.90),
        "p95": percentile(values, 0.95),
        "p99": percentile(values, 0.99),
        "max": max(values),
    }


def read_bag(path):
    reader = rosbag2_py.SequentialReader()
    reader.open(
        rosbag2_py.StorageOptions(uri=path, storage_id="sqlite3"),
        rosbag2_py.ConverterOptions("cdr", "cdr"),
    )
    types = {entry.name: entry.type for entry in reader.get_all_topics_and_types()}
    wanted = {
        "/lio_sam/pipeline_timing",
        "/lio_sam/correction_event",
        "/lio_sam/mapping/correction_event",
        "/lio_sam/map_odom_correction",
        "/lio_sam/epoch_odometry",
        "/lio_sam/localization_fault",
    }
    reader.set_filter(rosbag2_py.StorageFilter(topics=list(wanted)))
    messages = []
    while reader.has_next():
        topic, data, bag_stamp = reader.read_next()
        cls = get_message(types[topic])
        messages.append((topic, bag_stamp, deserialize_message(data, cls)))
    return messages


def parse_proc_sample(sample):
    match = re.match(r"^(\d+) \((.*)\) (.*)$", sample["stat"])
    if match is None:
        return None
    fields = match.group(3).split()
    if len(fields) < 22:
        return None
    status = {
        key: int(value)
        for key, value in re.findall(r"([^,:=]+):?=([0-9]+)",
                                     sample.get("status", ""))
    }
    sched = sample.get("schedstat", "").split()
    if len(sched) < 3:
        return None
    return {
        "time": float(sample["time"]),
        "pid": int(sample["pid"]),
        "comm": match.group(2),
        # fields starts at proc(5) field 3 (state).
        "cpu_ticks": int(fields[11]) + int(fields[12]),
        "threads": int(fields[17]),
        "rss_pages": int(fields[21]),
        "rss_kb": status.get("VmRSS", 0),
        "voluntary_context_switches": status.get(
            "voluntary_ctxt_switches", 0),
        "involuntary_context_switches": status.get(
            "nonvoluntary_ctxt_switches", 0),
        "sched_runtime_ns": int(sched[0]),
        "sched_wait_ns": int(sched[1]),
        "sched_timeslices": int(sched[2]),
    }


def summarize_process_samples(samples):
    parsed = [item for item in (parse_proc_sample(sample)
                                for sample in samples) if item]
    by_process = {}
    for sample in parsed:
        by_process.setdefault((sample["pid"], sample["comm"]), []).append(sample)
    result = {}
    ticks_per_second = os.sysconf("SC_CLK_TCK")
    for (_, comm), entries in by_process.items():
        entries.sort(key=lambda item: item["time"])
        first = entries[0]
        last = entries[-1]
        elapsed = max(last["time"] - first["time"], 0.0)
        cpu_seconds = max(last["cpu_ticks"] - first["cpu_ticks"], 0) / ticks_per_second
        sched_runtime = max(
            last["sched_runtime_ns"] - first["sched_runtime_ns"], 0) * 1e-9
        sched_wait = max(
            last["sched_wait_ns"] - first["sched_wait_ns"], 0) * 1e-9
        runnable = sched_runtime + sched_wait
        result[comm] = {
            "samples": len(entries),
            "elapsed_sec": elapsed,
            "cpu_sec": cpu_seconds,
            "average_one_core_percent": (
                cpu_seconds / elapsed * 100.0 if elapsed else None),
            "scheduler_runtime_sec": sched_runtime,
            "scheduler_wait_sec": sched_wait,
            "scheduler_wait_fraction": (
                sched_wait / runnable if runnable else None),
            "scheduler_timeslices": max(
                last["sched_timeslices"] - first["sched_timeslices"], 0),
            "voluntary_context_switches": max(
                last["voluntary_context_switches"] -
                first["voluntary_context_switches"], 0),
            "involuntary_context_switches": max(
                last["involuntary_context_switches"] -
                first["involuntary_context_switches"], 0),
            "max_threads": max(item["threads"] for item in entries),
            "max_rss_kb": max(item["rss_kb"] for item in entries),
        }
    return result


def summarize_thread_samples(samples):
    by_thread = {}
    for raw in samples:
        sample = parse_proc_sample(raw)
        if sample is None:
            continue
        sample["tid"] = int(raw["tid"])
        by_thread.setdefault(
            (sample["pid"], sample["tid"], sample["comm"]), []).append(sample)
    ticks_per_second = os.sysconf("SC_CLK_TCK")
    thread_results = []
    for (pid, tid, comm), entries in by_thread.items():
        entries.sort(key=lambda item: item["time"])
        first = entries[0]
        last = entries[-1]
        elapsed = max(last["time"] - first["time"], 0.0)
        cpu_seconds = max(
            last["cpu_ticks"] - first["cpu_ticks"], 0) / ticks_per_second
        sched_runtime = max(
            last["sched_runtime_ns"] - first["sched_runtime_ns"], 0) * 1e-9
        sched_wait = max(
            last["sched_wait_ns"] - first["sched_wait_ns"], 0) * 1e-9
        runnable = sched_runtime + sched_wait
        thread_results.append({
            "pid": pid,
            "tid": tid,
            "comm": comm,
            "samples": len(entries),
            "elapsed_sec": elapsed,
            "cpu_sec": cpu_seconds,
            "average_one_core_percent": (
                cpu_seconds / elapsed * 100.0 if elapsed else None),
            "scheduler_runtime_sec": sched_runtime,
            "scheduler_wait_sec": sched_wait,
            "scheduler_wait_fraction": (
                sched_wait / runnable if runnable else None),
        })
    by_process = {}
    for item in thread_results:
        process = by_process.setdefault(item["comm"], {
            "observed_threads": 0,
            "cpu_sec": 0.0,
            "scheduler_runtime_sec": 0.0,
            "scheduler_wait_sec": 0.0,
            "busiest_threads": [],
        })
        process["observed_threads"] += 1
        process["cpu_sec"] += item["cpu_sec"]
        process["scheduler_runtime_sec"] += item["scheduler_runtime_sec"]
        process["scheduler_wait_sec"] += item["scheduler_wait_sec"]
        process["busiest_threads"].append(item)
    for process in by_process.values():
        runnable = (process["scheduler_runtime_sec"] +
                    process["scheduler_wait_sec"])
        process["scheduler_wait_fraction"] = (
            process["scheduler_wait_sec"] / runnable if runnable else None)
        process["busiest_threads"] = sorted(
            process["busiest_threads"],
            key=lambda item: item["cpu_sec"], reverse=True)[:5]
    return by_process


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("run_root")
    args = parser.parse_args()
    messages = read_bag(os.path.join(args.run_root, "output_bag"))
    stages = {}
    correction_ages = []
    correction_stale = 0
    correction_events = 0
    raw_events = 0
    epoch_count = 0
    target_count = 0
    correction_status_counts = collections.Counter()
    correction_acceptance_counts = collections.Counter()
    invalid_accepted_statuses = 0
    correction_sequence = []
    localization_faults = []
    for topic, _, message in messages:
        if topic == "/lio_sam/pipeline_timing":
            try:
                payload = json.loads(message.data)
            except json.JSONDecodeError:
                continue
            stages.setdefault(payload.get("stage", "unknown"), []).append(payload)
        elif topic == "/lio_sam/correction_event" and message.source == 1:
            correction_events += 1
            correction_ages.append(float(message.arrival_delay_sec))
            correction_stale += float(message.arrival_delay_sec) > 0.5
        elif topic == "/lio_sam/mapping/correction_event" and message.source == 1:
            raw_events += 1
            match = re.search(r"status=([A-Z_]+)", message.reason)
            status = match.group(1) if match else "UNKNOWN"
            correction_status_counts[status] += 1
            accepted = bool(message.accepted)
            correction_acceptance_counts[f"{status}:{str(accepted).lower()}"] += 1
            invalid_accepted_statuses += accepted and status != "CONVERGED"
            stamp = (float(message.header.stamp.sec) +
                     float(message.header.stamp.nanosec) * 1e-9)
            correction_sequence.append((stamp, accepted))
        elif topic == "/lio_sam/epoch_odometry":
            epoch_count += 1
        elif topic == "/lio_sam/map_odom_correction":
            target_count += 1
        elif topic == "/lio_sam/localization_fault":
            localization_faults.append(message.data)

    maps = stages.get("map_summary", [])
    images = stages.get("image_summary", [])
    image_queue_events = stages.get("image_queue_event", [])
    features = stages.get("feature_summary", [])
    map_input_events = stages.get("map_input_event", [])
    workers = stages.get("imu_worker_summary", [])
    enqueued = stages.get("correction_enqueued", [])
    raw_received = stages.get("raw_event_received", [])
    finalized = stages.get("epoch_finalized", [])
    final_published = stages.get("final_event_published", [])

    longest_rejection = {
        "duration_sec": 0.0,
        "count": 0,
        "start_sec": None,
        "end_sec": None,
    }
    rejection_start = None
    rejection_count = 0
    for stamp, accepted in correction_sequence:
        if accepted:
            rejection_start = None
            rejection_count = 0
            continue
        if rejection_start is None:
            rejection_start = stamp
            rejection_count = 0
        rejection_count += 1
        duration = stamp - rejection_start
        if duration > longest_rejection["duration_sec"]:
            longest_rejection = {
                "duration_sec": duration,
                "count": rejection_count,
                "start_sec": rejection_start,
                "end_sec": stamp,
            }

    queue_counter_entries = images + image_queue_events
    final_queue_counters = {}
    if queue_counter_entries:
        final_entry = max(
            queue_counter_entries,
            key=lambda item: int(item.get("steady_ns", 0)))
        for key in ("received_total", "enqueued_total", "processed_total",
                    "dropped_total"):
            if key in final_entry:
                final_queue_counters[key] = int(final_entry[key])
        received = final_queue_counters.get(
            "received_total", final_queue_counters.get("enqueued_total"))
        processed = final_queue_counters.get("processed_total")
        dropped = final_queue_counters.get("dropped_total")
        if received is not None and processed is not None and dropped is not None:
            final_queue_counters["unaccounted_total"] = (
                received - processed - dropped)

    feature_final_counters = {}
    if features:
        final_feature = max(
            features, key=lambda item: int(item.get("steady_ns", 0)))
        for key in ("received_total", "published_total"):
            if key in final_feature:
                feature_final_counters[key] = int(final_feature[key])

    map_counter_entries = maps + map_input_events
    map_final_counters = {}
    if map_counter_entries:
        final_map = max(
            map_counter_entries,
            key=lambda item: int(item.get("steady_ns", 0)))
        for key in ("received_total", "processed_total", "throttled_total"):
            if key in final_map:
                map_final_counters[key] = int(final_map[key])
        received = map_final_counters.get("received_total")
        processed = map_final_counters.get("processed_total")
        throttled = map_final_counters.get("throttled_total")
        if received is not None and processed is not None and throttled is not None:
            map_final_counters["unaccounted_total"] = (
                received - processed - throttled)

    summary = {
        "run_root": args.run_root,
        "message_counts": {
            "map_summary": len(maps),
            "image_summary": len(images),
            "image_queue_event": len(image_queue_events),
            "feature_summary": len(features),
            "map_input_event": len(map_input_events),
            "correction_enqueued": len(enqueued),
            "imu_worker_summary": len(workers),
            "raw_event_received": len(raw_received),
            "epoch_finalized": len(finalized),
            "final_event_published_timing": len(final_published),
            "raw_scan_events": raw_events,
            "final_scan_events": correction_events,
            "epoch_odometry": epoch_count,
            "map_odom_targets": target_count,
            "localization_faults": len(localization_faults),
        },
        "scan_status_counts": dict(correction_status_counts),
        "scan_acceptance_counts": dict(correction_acceptance_counts),
        "invalid_accepted_statuses": invalid_accepted_statuses,
        "longest_rejection": longest_rejection,
        "localization_fault_messages": localization_faults,
        "image_queue_final_counters": final_queue_counters,
        "feature_final_counters": feature_final_counters,
        "map_final_counters": map_final_counters,
        "intra_process_flags": {
            "image_all_true": bool(images) and all(
                bool(item.get("intra_process", False)) for item in images),
            "feature_all_true": bool(features) and all(
                bool(item.get("intra_process", False)) for item in features),
            "map_all_true": bool(map_counter_entries) and all(
                bool(item.get("intra_process", False))
                for item in map_counter_entries),
        },
        "correction_arrival_delay_sec": describe(correction_ages),
        "correction_over_0_5": correction_stale,
        "map_header_age_sec": describe([
            (int(item["ros_now_ns"]) - int(item["stamp_ns"])) * 1e-9
            for item in maps]),
        "image_header_age_sec": describe([
            (int(item["ros_now_ns"]) - int(item["stamp_ns"])) * 1e-9
            for item in images]),
        "image_callback_ms": describe([
            float(item["callback_total_ms"]) for item in images]),
        "image_queue_wait_ms": describe([
            float(item["queue_wait_ms"]) for item in images
            if "queue_wait_ms" in item]),
        "image_scan_duration_ms": describe([
            float(item["scan_duration_ms"]) for item in images
            if "scan_duration_ms" in item]),
        "image_scan_age_at_process_ms": describe([
            float(item["scan_age_at_process_ms"]) for item in images
            if "scan_age_at_process_ms" in item]),
        "image_queue_events_by_reason": dict(collections.Counter(
            str(item.get("reason", "UNKNOWN"))
            for item in image_queue_events)),
        "image_cache_convert_ms": describe([
            float(item["cache_convert_ms"]) for item in images]),
        "image_deskew_info_ms": describe([
            float(item["deskew_info_ms"]) for item in images]),
        "image_project_ms": describe([
            float(item["project_ms"]) for item in images]),
        "image_extract_ms": describe([
            float(item["extract_ms"]) for item in images]),
        "image_publish_ms": describe([
            float(item["publish_ms"]) for item in images]),
        "feature_header_age_sec": describe([
            (int(item["ros_now_ns"]) - int(item["stamp_ns"])) * 1e-9
            for item in features]),
        "feature_callback_ms": describe([
            float(item["callback_total_ms"]) for item in features]),
        "feature_decode_ms": describe([
            float(item["decode_ms"]) for item in features]),
        "feature_smoothness_ms": describe([
            float(item["smoothness_ms"]) for item in features]),
        "feature_occlusion_ms": describe([
            float(item["occlusion_ms"]) for item in features]),
        "feature_extract_ms": describe([
            float(item["extract_ms"]) for item in features]),
        "feature_publish_ms": describe([
            float(item["publish_ms"]) for item in features]),
        "map_callback_ms": describe([
            float(item["callback_total_ms"]) for item in maps]),
        "map_to_scan_end_ms": describe([
            float(item["callback_to_scan_ms"]) for item in maps]),
        "map_decode_ms": describe([
            float(item["decode_ms"]) for item in maps if "decode_ms" in item]),
        "map_lock_wait_ms": describe([
            float(item["lock_wait_ms"]) for item in maps
            if "lock_wait_ms" in item]),
        "map_surrounding_map_ms": describe([
            float(item["surrounding_map_ms"]) for item in maps
            if "surrounding_map_ms" in item]),
        "map_downsample_ms": describe([
            float(item["downsample_ms"]) for item in maps
            if "downsample_ms" in item]),
        "map_scan_optimization_ms": describe([
            float(item["scan_optimization_ms"]) for item in maps
            if "scan_optimization_ms" in item]),
        "map_scan_to_graph_ms": describe([
            float(item["scan_to_graph_ms"]) for item in maps]),
        "imu_worker_queue_wait_ms": describe([
            float(item["queue_wait_ms"]) for item in workers]),
        "imu_worker_processing_ms": describe([
            float(item["processing_ms"]) for item in workers]),
        "imu_depth_at_enqueue": describe([
            int(item["imu_depth_at_enqueue"]) for item in workers]),
        "odom_depth_at_enqueue": describe([
            int(item["odom_depth_at_enqueue"]) for item in workers]),
        "consecutive_imu_before_correction": describe([
            int(item["consecutive_imu_before_correction"])
            for item in workers]),
        "epoch_finalized_with_waiting_event": sum(
            int(item.get("matching_pending_events", 0)) > 0
            for item in finalized),
        "raw_event_arrived_after_epoch": sum(
            bool(item.get("epoch_already_available", False))
            for item in raw_received),
    }

    by_stage_stamp = {}
    for stage, entries in stages.items():
        for item in entries:
            stamp = item.get("stamp_ns")
            if stamp is not None:
                by_stage_stamp.setdefault(int(stamp), {})[stage] = item
    map_to_enqueue = []
    enqueue_to_final = []
    map_to_final = []
    image_to_feature_queue = []
    feature_to_map_queue = []
    for joined in by_stage_stamp.values():
        map_item = joined.get("map_summary")
        enqueue_item = joined.get("correction_enqueued")
        final_item = joined.get("final_event_published")
        image_item = joined.get("image_summary")
        feature_item = joined.get("feature_summary")
        if map_item and enqueue_item:
            map_to_enqueue.append(
                (int(enqueue_item["steady_ns"]) -
                 int(map_item["steady_ns"])) * 1e-6)
        if enqueue_item and final_item:
            enqueue_to_final.append(
                (int(final_item["steady_ns"]) -
                 int(enqueue_item["steady_ns"])) * 1e-6)
        if map_item and final_item:
            map_to_final.append(
                (int(final_item["steady_ns"]) -
                 int(map_item["steady_ns"])) * 1e-6)
        if image_item and feature_item:
            feature_enter = (int(feature_item["steady_ns"]) -
                             float(feature_item["callback_total_ms"]) * 1e6)
            image_to_feature_queue.append(
                (feature_enter - int(image_item["steady_ns"])) * 1e-6)
        if feature_item and map_item:
            feature_to_map_queue.append(
                (int(map_item["callback_enter_ns"]) -
                 int(feature_item["steady_ns"])) * 1e-6)
    summary["map_publish_to_enqueue_ms"] = describe(map_to_enqueue)
    summary["enqueue_to_final_event_ms"] = describe(enqueue_to_final)
    summary["map_publish_to_final_event_ms"] = describe(map_to_final)
    summary["image_publish_to_feature_callback_ms"] = describe(
        image_to_feature_queue)
    summary["feature_publish_to_map_callback_ms"] = describe(
        feature_to_map_queue)

    final_age_by_stamp = {
        int(item["stamp_ns"]): float(item["arrival_delay_sec"])
        for item in final_published
        if "stamp_ns" in item and "arrival_delay_sec" in item
    }
    downstream_age_increase = []
    for item in maps:
        stamp = int(item["stamp_ns"])
        if stamp in final_age_by_stamp:
            map_age = (int(item["ros_now_ns"]) - stamp) * 1e-9
            downstream_age_increase.append(final_age_by_stamp[stamp] - map_age)
    summary["map_to_final_age_increase_sec"] = describe(
        downstream_age_increase)

    samples_path = os.path.join(args.run_root, "process_samples.jsonl")
    samples = []
    if os.path.exists(samples_path):
        with open(samples_path, encoding="utf-8") as stream:
            for line in stream:
                try:
                    samples.append(json.loads(line))
                except json.JSONDecodeError:
                    pass
    summary["process_sample_count"] = len(samples)
    summary["processes"] = summarize_process_samples(samples)

    thread_samples_path = os.path.join(args.run_root, "thread_samples.jsonl")
    thread_samples = []
    if os.path.exists(thread_samples_path):
        with open(thread_samples_path, encoding="utf-8") as stream:
            for line in stream:
                try:
                    thread_samples.append(json.loads(line))
                except json.JSONDecodeError:
                    pass
    summary["thread_sample_count"] = len(thread_samples)
    summary["threads"] = summarize_thread_samples(thread_samples)

    output = os.path.join(args.run_root, "analysis.json")
    with open(output, "w", encoding="utf-8") as stream:
        json.dump(summary, stream, ensure_ascii=False, indent=2)
    print(json.dumps(summary, ensure_ascii=False, indent=2))


if __name__ == "__main__":
    main()
