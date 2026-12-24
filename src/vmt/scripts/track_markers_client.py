#!/usr/bin/env python3
"""Minimal client for /vmt/track_markers.

  start   send a goal and hold it; Ctrl-C cancels it and waits for the result
  stop    cancel the active goal, whichever client sent it

Exit code 0: canceled as requested. 1: rejected, aborted or no server.
"""
import argparse
import signal
import sys

import rclpy
from action_msgs.msg import GoalStatus
from action_msgs.srv import CancelGoal
from rclpy.action import ActionClient
from rclpy.signals import SignalHandlerOptions
from vmt.action import TrackMarkers

ACTION = '/vmt/track_markers'
STATUS = {GoalStatus.STATUS_SUCCEEDED: 'SUCCEEDED',
          GoalStatus.STATUS_CANCELED: 'CANCELED',
          GoalStatus.STATUS_ABORTED: 'ABORTED'}


def start(node, timeout):
    interrupted = []
    for s in (signal.SIGINT, signal.SIGTERM):
        signal.signal(s, lambda *_: interrupted.append(True))
    client = ActionClient(node, TrackMarkers, ACTION)
    if not client.wait_for_server(timeout_sec=timeout):
        print('no action server', flush=True)
        return 1
    sent = client.send_goal_async(TrackMarkers.Goal())
    rclpy.spin_until_future_complete(node, sent, timeout_sec=timeout)
    handle = sent.result()
    if handle is None or not handle.accepted:
        print('goal REJECTED' if handle else 'no goal response', flush=True)
        return 1
    print('goal ACCEPTED, tracking (Ctrl-C to stop)', flush=True)
    result = handle.get_result_async()
    canceling = False
    while not result.done():
        rclpy.spin_once(node, timeout_sec=0.1)
        if interrupted and not canceling:
            canceling = True
            handle.cancel_goal_async()
    r = result.result()
    print(f'goal {STATUS.get(r.status, r.status)} success={r.result.success}', flush=True)
    return 0 if r.status == GoalStatus.STATUS_CANCELED else 1


def stop(node, timeout):
    client = node.create_client(CancelGoal, ACTION + '/_action/cancel_goal')
    if not client.wait_for_service(timeout_sec=timeout):
        print('no action server', flush=True)
        return 1
    # An all-zero goal id and stamp cancels every active goal.
    future = client.call_async(CancelGoal.Request())
    rclpy.spin_until_future_complete(node, future, timeout_sec=timeout)
    n = len(future.result().goals_canceling) if future.result() else 0
    print(f'canceling {n} goal(s)', flush=True)
    return 0 if n else 1


def main():
    parser = argparse.ArgumentParser(
        description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument('command', choices=('start', 'stop'))
    parser.add_argument('--timeout', type=float, default=10.0, help='seconds to wait for the server')
    args = parser.parse_args(rclpy.utilities.remove_ros_args(sys.argv)[1:])
    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    node = rclpy.create_node('track_markers_client')
    try:
        return {'start': start, 'stop': stop}[args.command](node, args.timeout)
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    sys.exit(main())
