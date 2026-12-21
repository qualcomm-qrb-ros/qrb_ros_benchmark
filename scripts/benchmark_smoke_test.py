# Copyright (c) 2026 Qualcomm Innovation Center, Inc. All rights reserved.
# SPDX-License-Identifier: BSD-3-Clause-Clear

"""Synthetic playback/monitor checks; optional DMA cases require a target device."""
import argparse
import json
import pathlib
import signal
import subprocess
import time

import rclpy
from rclpy.parameter import Parameter
from composition_interfaces.srv import LoadNode
from sensor_msgs.msg import Image, Imu
from ros2_benchmark_interfaces.srv import StartRecording, PlayMessages, StartMonitoring, StopMonitoring

parser = argparse.ArgumentParser(description=__doc__)
parser.add_argument('--include-dma', action='store_true',
                    help='Also exercise QRB/DMABuf image adapters on a DMA-capable target')
parser.add_argument('--output', type=pathlib.Path, default=pathlib.Path('functional-results'))
args = parser.parse_args()
OUT = args.output
OUT.mkdir(parents=True, exist_ok=True)

def run_case(fmt, msg_type, case_name):
    log = open(OUT / (case_name + '.log'), 'w')
    proc = subprocess.Popen(['ros2', 'run', 'rclcpp_components', 'component_container_mt',
                             '--ros-args', '-r', '__node:=fr_container'], stdout=log, stderr=log)
    node = rclpy.create_node('fr_controller_' + case_name)
    result = {'format': fmt, 'status': 'FAIL'}

    def client(kind, name):
        c = node.create_client(kind, name)
        if not c.wait_for_service(timeout_sec=20):
            raise RuntimeError('Service unavailable: ' + name)
        return c

    def await_result(future, timeout=25):
        rclpy.spin_until_future_complete(node, future, timeout_sec=timeout)
        if not future.done():
            raise RuntimeError('Service timeout')
        if future.exception() is not None:
            raise future.exception()
        return future.result()

    try:
        loader = client(LoadNode, '/fr_container/_container/load_node')
        for plugin, name, params, remaps in [
            ('QrbPlaybackNode', 'playback', {'data_formats': [fmt]}, ['input0:=/fr_output', 'buffer/input0:=/fr_buffer']),
            ('QrbMonitorNode', 'monitor', {'monitor_data_format': fmt, 'monitor_index': 0}, ['output:=/fr_output']),
        ]:
            req = LoadNode.Request()
            req.package_name = 'qrb_ros_benchmark'
            req.plugin_name = 'qrb_ros::benchmark::' + plugin
            req.node_name = name
            req.parameters = [Parameter(k, value=v).to_parameter_msg() for k, v in params.items()]
            req.remap_rules = remaps
            res = await_result(loader.call_async(req))
            if not res.success:
                raise RuntimeError('Component load failed: ' + res.error_message)
        rec = client(StartRecording, '/start_recording')
        play = client(PlayMessages, '/play_messages')
        start = client(StartMonitoring, '/monitor_node0_start_monitoring')
        stop = client(StopMonitoring, '/monitor_node0_stop_monitoring')
        pub = node.create_publisher(msg_type, '/fr_buffer', 100)
        until = time.monotonic() + 10
        while pub.get_subscription_count() == 0 and time.monotonic() < until:
            rclpy.spin_once(node, timeout_sec=0.1)
        if pub.get_subscription_count() == 0:
            raise RuntimeError('No buffer subscription')
        # Allow DDS discovery of the playback-to-monitor connection.
        deadline = time.monotonic() + 10
        while node.count_subscribers('/fr_output') == 0 and time.monotonic() < deadline:
            rclpy.spin_once(node, timeout_sec=0.1)
        if node.count_subscribers('/fr_output') == 0:
            raise RuntimeError('No monitor subscription')
        request = StartRecording.Request(buffer_length=10, timeout=10)
        future = rec.call_async(request)
        for i in range(30):
            msg = msg_type()
            msg.header.stamp = node.get_clock().now().to_msg()
            msg.header.frame_id = 'synthetic_validation'
            if msg_type is Image:
                msg.width, msg.height, msg.encoding, msg.step = 64, 48, 'rgb8', 192
                msg.data = bytes([i % 256]) * (64 * 48 * 3)
            else:
                msg.orientation.w = 1.0
                msg.linear_acceleration.z = 9.81
            pub.publish(msg)
            rclpy.spin_once(node, timeout_sec=0.05)
        recorded = await_result(future)
        result['recorded_messages'] = recorded.recorded_message_count
        if not recorded.success or recorded.recorded_message_count != 10:
            raise RuntimeError('Recording failed or unexpected message count')
        await_result(start.call_async(StartMonitoring.Request(message_count=100)))
        played = await_result(play.call_async(PlayMessages.Request(message_count=100, target_publisher_rate=30.0)))
        time.sleep(1)
        monitored = await_result(stop.call_async(StopMonitoring.Request()))
        result['play_success'] = played.success
        result['published_messages'] = len(played.timestamps.timestamps_ns)
        result['monitored_messages'] = len(monitored.end_timestamps.timestamps_ns)
        times = monitored.end_timestamps.timestamps_ns
        result['observed_hz'] = (len(times)-1)*1e9/(times[-1]-times[0]) if len(times)>1 else None
        if not played.success or result['published_messages'] != 100 or result['monitored_messages'] != 100:
            raise RuntimeError('Playback or message delivery count mismatch')
        result['status'] = 'PASS'
    except Exception as exc:
        result['error'] = str(exc)
    finally:
        node.destroy_node()
        proc.send_signal(signal.SIGINT)
        try:
            proc.wait(timeout=10)
        except subprocess.TimeoutExpired:
            proc.kill()
            proc.wait()
        log.close()
    return result

rclpy.init()
results = []
cases = [
    ('sensor_msgs/msg/Image', Image, 'standard_image'),
    ('qrb_ros/transport/type/Imu', Imu, 'qrb_imu_synthetic'),
]
if args.include_dma:
    cases += [
        ('qrb_ros/transport/type/Image', Image, 'qrb_image'),
        ('dmabuf_transport/type/Image', Image, 'dmabuf_image'),
    ]
for fmt, cls, name in cases:
    result = run_case(fmt, cls, name)
    results.append(result)
    print(json.dumps(result), flush=True)
    (OUT / 'results.json').write_text(json.dumps(results, indent=2))
rclpy.shutdown()
raise SystemExit(0 if all(r['status'] == 'PASS' for r in results) else 1)
