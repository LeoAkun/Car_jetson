#!/usr/bin/env python3
"""Publish validated traffic-light detector results as a ROS 2 state topic."""

import json
import math
from numbers import Integral, Real
import socket
import threading
import time

import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from std_msgs.msg import String


RESULT_FIELDS = {'state', 'confidence', 'bbox'}
VALID_STATES = {'RED', 'GREEN', 'UNKNOWN'}
DEFAULT_MAX_RESULT_LINE_BYTES = 4096


def normalize_result(result):
    """Return one strictly validated detector result."""
    if not isinstance(result, dict):
        raise ValueError('result must be a JSON object')
    if set(result) != RESULT_FIELDS:
        raise ValueError(
            'result fields must be exactly state, confidence and bbox')

    state = result['state']
    if not isinstance(state, str) or state not in VALID_STATES:
        raise ValueError('state must be RED, GREEN or UNKNOWN')

    confidence_value = result['confidence']
    if (isinstance(confidence_value, bool)
            or not isinstance(confidence_value, Real)):
        raise ValueError('confidence must be a number')
    confidence = float(confidence_value)
    if not math.isfinite(confidence) or not 0.0 <= confidence <= 1.0:
        raise ValueError('confidence must be finite and between 0 and 1')

    bbox_value = result['bbox']
    if not isinstance(bbox_value, list):
        raise ValueError('bbox must be an array')
    if len(bbox_value) not in (0, 4):
        raise ValueError('bbox must be empty or contain four coordinates')

    bbox = []
    for coordinate in bbox_value:
        if (isinstance(coordinate, bool)
                or not isinstance(coordinate, Integral)):
            raise ValueError('bbox coordinates must be integers')
        coordinate = int(coordinate)
        if coordinate < 0:
            raise ValueError('bbox coordinates must not be negative')
        bbox.append(coordinate)

    if bbox:
        x1, y1, x2, y2 = bbox
        if x1 >= x2 or y1 >= y2:
            raise ValueError('bbox must satisfy x1 < x2 and y1 < y2')

    if state == 'UNKNOWN':
        return {'state': 'UNKNOWN', 'confidence': 0.0, 'bbox': []}
    if not bbox:
        raise ValueError('RED and GREEN results require a bounding box')
    return {'state': state, 'confidence': confidence, 'bbox': bbox}


class ResultLineParser:
    """Incrementally parse newline-delimited JSON from a TCP stream."""

    def __init__(self, max_line_bytes=DEFAULT_MAX_RESULT_LINE_BYTES):
        if type(max_line_bytes) is not int or max_line_bytes <= 0:
            raise ValueError('max_line_bytes must be a positive integer')
        self.max_line_bytes = max_line_bytes
        self.buffer = bytearray()

    def feed(self, data):
        """Add TCP bytes and return all complete JSON objects."""
        if not isinstance(data, bytes):
            raise TypeError('TCP input must be bytes')

        self.buffer.extend(data)
        results = []
        while True:
            newline_index = self.buffer.find(b'\n')
            if newline_index < 0:
                break
            line = bytes(self.buffer[:newline_index])
            del self.buffer[:newline_index + 1]
            if not line:
                continue
            if len(line) > self.max_line_bytes:
                self.buffer.clear()
                raise ValueError('result line is too large')
            try:
                results.append(json.loads(line.decode('utf-8')))
            except (UnicodeDecodeError, json.JSONDecodeError) as exc:
                self.buffer.clear()
                raise ValueError('invalid result JSON line') from exc

        if len(self.buffer) > self.max_line_bytes:
            self.buffer.clear()
            raise ValueError('result line is too large')
        return results

    def finish(self):
        """Reject a connection that ends in the middle of a JSON line."""
        if self.buffer:
            buffered = len(self.buffer)
            self.buffer.clear()
            raise ValueError(
                f'truncated result line: {buffered} buffered bytes')


def _positive_finite(name, value):
    if (isinstance(value, bool)
            or not isinstance(value, (int, float))
            or not math.isfinite(value)
            or value <= 0.0):
        raise ValueError(f'{name} must be a positive finite number')
    return float(value)


class TrafficLightBridge(Node):
    """Receive the detector result stream without blocking ROS callbacks."""

    def __init__(self):
        super().__init__('traffic_light_bridge')

        defaults = {
            'detector_host': '192.168.1.150',
            'result_port': 12345,
            'state_topic': '/traffic_light/state',
            'connect_timeout_sec': 3.0,
            'read_timeout_sec': 0.5,
            'stale_timeout_sec': 2.0,
            'watchdog_period_sec': 0.2,
            'unknown_republish_sec': 1.0,
            'reconnect_initial_sec': 1.0,
            'reconnect_max_sec': 10.0,
            'max_result_line_bytes': DEFAULT_MAX_RESULT_LINE_BYTES,
        }
        for name, default in defaults.items():
            self.declare_parameter(name, default)
        values = {
            name: self.get_parameter(name).value for name in defaults
        }
        self._validate_parameters(values)

        self.detector_host = values['detector_host'].strip()
        self.result_port = values['result_port']
        self.state_topic = values['state_topic'].strip()
        self.connect_timeout_sec = float(values['connect_timeout_sec'])
        self.read_timeout_sec = float(values['read_timeout_sec'])
        self.stale_timeout_sec = float(values['stale_timeout_sec'])
        self.watchdog_period_sec = float(values['watchdog_period_sec'])
        self.unknown_republish_sec = float(values['unknown_republish_sec'])
        self.reconnect_initial_sec = float(values['reconnect_initial_sec'])
        self.reconnect_max_sec = float(values['reconnect_max_sec'])
        self.max_result_line_bytes = values['max_result_line_bytes']

        qos = QoSProfile(depth=1)
        qos.reliability = ReliabilityPolicy.RELIABLE
        qos.durability = DurabilityPolicy.VOLATILE
        self.state_publisher = self.create_publisher(
            String, self.state_topic, qos)

        self._state_lock = threading.RLock()
        self._socket_lock = threading.Lock()
        self._stop_event = threading.Event()
        self._socket = None
        self._destroying = False
        self._current_state = None
        self._last_valid_receive_monotonic = None
        self._last_publish_monotonic = 0.0

        self.watchdog_timer = self.create_timer(
            self.watchdog_period_sec, self._watchdog_callback)
        self._publish_unknown('bridge startup', force=True)

        self.network_thread = threading.Thread(
            target=self._network_loop,
            name='traffic-light-result-client',
            daemon=False,
        )
        self.network_thread.start()
        self.get_logger().info(
            'Traffic-light bridge ready: '
            f'{self.detector_host}:{self.result_port} -> '
            f'{self.state_topic}, stale={self.stale_timeout_sec:.2f}s')

    @staticmethod
    def _validate_parameters(values):
        host = values['detector_host']
        if not isinstance(host, str) or not host.strip() or '\x00' in host:
            raise ValueError(
                'detector_host must be a non-empty host name or IP')

        port = values['result_port']
        if type(port) is not int or not 1 <= port <= 65535:
            raise ValueError('result_port must be an integer in 1..65535')

        topic = values['state_topic']
        if not isinstance(topic, str) or not topic.strip():
            raise ValueError('state_topic must be non-empty')

        numeric_names = (
            'connect_timeout_sec',
            'read_timeout_sec',
            'stale_timeout_sec',
            'watchdog_period_sec',
            'unknown_republish_sec',
            'reconnect_initial_sec',
            'reconnect_max_sec',
        )
        for name in numeric_names:
            _positive_finite(name, values[name])

        if values['watchdog_period_sec'] > values['stale_timeout_sec']:
            raise ValueError(
                'watchdog_period_sec must not exceed stale_timeout_sec')
        if values['reconnect_initial_sec'] > values['reconnect_max_sec']:
            raise ValueError(
                'reconnect_initial_sec must not exceed reconnect_max_sec')

        maximum = values['max_result_line_bytes']
        if type(maximum) is not int or maximum <= 0:
            raise ValueError(
                'max_result_line_bytes must be a positive integer')

    def _publish_result(self, result):
        now = time.monotonic()
        state = result['state']
        with self._state_lock:
            previous = self._current_state
            self._last_valid_receive_monotonic = now
            self._current_state = state
            self._last_publish_monotonic = now
            self.state_publisher.publish(String(data=state))

        if state != previous:
            self.get_logger().info(
                f'Traffic-light state: {previous or "NONE"} -> {state}, '
                f'confidence={result["confidence"]:.3f}, '
                f'bbox={result["bbox"]}')

    def _publish_unknown(self, reason, force=False):
        now = time.monotonic()
        with self._state_lock:
            repeat_due = (
                now - self._last_publish_monotonic
                >= self.unknown_republish_sec)
            if (not force
                    and self._current_state == 'UNKNOWN'
                    and not repeat_due):
                return
            previous = self._current_state
            self._current_state = 'UNKNOWN'
            self._last_publish_monotonic = now
            self.state_publisher.publish(String(data='UNKNOWN'))

        if previous != 'UNKNOWN':
            self.get_logger().warning(
                f'Traffic-light state degraded to UNKNOWN: {reason}')

    def _watchdog_callback(self):
        if self._destroying:
            return
        now = time.monotonic()
        with self._state_lock:
            received = self._last_valid_receive_monotonic
            stale = (
                received is None
                or now - received >= self.stale_timeout_sec)
        if stale:
            self._publish_unknown(
                'no fresh detector result before stale timeout')

    def _network_loop(self):
        reconnect_delay = self.reconnect_initial_sec
        while not self._stop_event.is_set():
            connection = None
            connected = False
            try:
                connection = socket.create_connection(
                    (self.detector_host, self.result_port),
                    timeout=self.connect_timeout_sec,
                )
                connection.settimeout(self.read_timeout_sec)
                connection.setsockopt(
                    socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)

                if self._stop_event.is_set():
                    return
                with self._socket_lock:
                    self._socket = connection
                connected = True
                reconnect_delay = self.reconnect_initial_sec
                self.get_logger().info(
                    'Connected to traffic-light result service: '
                    f'{self.detector_host}:{self.result_port}')

                parser = ResultLineParser(self.max_result_line_bytes)
                while not self._stop_event.is_set():
                    try:
                        data = connection.recv(4096)
                    except socket.timeout:
                        continue
                    if self._stop_event.is_set():
                        return
                    if not data:
                        parser.finish()
                        raise ConnectionError(
                            'detector closed the result connection')
                    for raw_result in parser.feed(data):
                        if self._stop_event.is_set():
                            return
                        self._publish_result(normalize_result(raw_result))

            except (OSError, ValueError, UnicodeError, RecursionError) as exc:
                if not self._stop_event.is_set():
                    self.get_logger().warning(
                        'Traffic-light result connection unavailable: '
                        f'{type(exc).__name__}: {exc}; retry in '
                        f'{reconnect_delay:.1f}s')
            finally:
                with self._socket_lock:
                    if self._socket is connection:
                        self._socket = None
                self._close_socket(connection)
                if connected and not self._stop_event.is_set():
                    self._publish_unknown(
                        'detector result connection disconnected',
                        force=True)

            if self._stop_event.wait(reconnect_delay):
                break
            reconnect_delay = min(
                self.reconnect_max_sec, reconnect_delay * 2.0)

    @staticmethod
    def _close_socket(connection):
        if connection is None:
            return
        try:
            connection.shutdown(socket.SHUT_RDWR)
        except OSError:
            pass
        try:
            connection.close()
        except OSError:
            pass

    def destroy_node(self):
        """Stop the TCP worker before destroying ROS resources."""
        if self._destroying:
            return True
        self._destroying = True
        self._stop_event.set()
        self.watchdog_timer.cancel()

        try:
            if rclpy.ok(context=self.context):
                self._publish_unknown('bridge shutdown', force=True)
        except Exception:
            pass

        with self._socket_lock:
            connection = self._socket
            self._socket = None
        self._close_socket(connection)

        if self.network_thread.is_alive():
            join_timeout = (
                self.connect_timeout_sec + self.read_timeout_sec + 2.0)
            self.network_thread.join(join_timeout)
        if self.network_thread.is_alive():
            self.get_logger().error(
                'TCP worker did not stop within the shutdown deadline')
        return super().destroy_node()


def main(args=None):
    """Run the traffic-light bridge node."""
    rclpy.init(args=args)
    node = None
    result = 0
    try:
        node = TrafficLightBridge()
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    except Exception as exc:
        rclpy.logging.get_logger('traffic_light_bridge').error(
            'Bridge startup or runtime failure: '
            f'{type(exc).__name__}: {exc}')
        result = 1
    finally:
        if node is not None:
            node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
    return result


if __name__ == '__main__':
    raise SystemExit(main())
