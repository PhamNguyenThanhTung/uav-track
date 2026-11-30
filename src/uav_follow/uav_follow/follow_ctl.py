"""Operator command line for follow mode: on | off | status.

    ros2 run uav_follow follow_ctl on
    ros2 run uav_follow follow_ctl off
    ros2 run uav_follow follow_ctl status

Thin wrapper over /motion_arbiter/enable (SetBool) and /motion_arbiter/status. It adds no flight
logic. `on` only enables the arbiter; the UAV moves horizontally only if the arbiter runs with
output_mode:=follow and altitude_control has enable_follow_input:=true.
"""
import argparse
import json
import sys

ENABLE_SERVICE = '/motion_arbiter/enable'
STATUS_TOPIC = '/motion_arbiter/status'


def format_status(raw: str) -> str:
    """One-line summary of a /motion_arbiter/status JSON payload."""
    try:
        s = json.loads(raw)
    except (TypeError, ValueError):
        return 'unreadable status: %r' % (raw,)

    def num(v, spec='%.2f'):
        return 'n/a' if v is None else spec % v

    return ('state=%s reason=%s target_valid=%s range_m=%s engage=%s rejects=%s' % (
        s.get('state'), s.get('reason'), s.get('meas_valid'), num(s.get('range_m')),
        s.get('engage_count'), s.get('consecutive_rejects')))


def parse_args(argv):
    ap = argparse.ArgumentParser(description='Follow mode on/off/status')
    ap.add_argument('command', choices=('on', 'off', 'status'))
    ap.add_argument('--timeout', type=float, default=5.0, help='seconds to wait for the node')
    return ap.parse_args(argv)


def main(argv=None):
    args = parse_args(sys.argv[1:] if argv is None else argv)
    import rclpy
    from rclpy.qos import QoSProfile, ReliabilityPolicy, DurabilityPolicy, HistoryPolicy
    from std_msgs.msg import String
    from std_srvs.srv import SetBool

    rclpy.init()
    node = rclpy.create_node('follow_ctl')
    code = 0
    try:
        if args.command in ('on', 'off'):
            client = node.create_client(SetBool, ENABLE_SERVICE)
            if not client.wait_for_service(timeout_sec=args.timeout):
                print('motion_arbiter is not running (no %s)' % ENABLE_SERVICE, file=sys.stderr)
                return 2
            req = SetBool.Request()
            req.data = args.command == 'on'
            fut = client.call_async(req)
            rclpy.spin_until_future_complete(node, fut, timeout_sec=args.timeout)
            if not fut.done():
                print('no response from motion_arbiter', file=sys.stderr)
                return 2
            res = fut.result()
            print('follow %s: %s (%s)' % (args.command, 'OK' if res.success else 'REFUSED',
                                          res.message))
            code = 0 if res.success else 1
        got = []
        qos = QoSProfile(reliability=ReliabilityPolicy.RELIABLE,
                         durability=DurabilityPolicy.VOLATILE,
                         history=HistoryPolicy.KEEP_LAST, depth=10)
        node.create_subscription(String, STATUS_TOPIC, lambda m: got.append(m.data), qos)
        end = node.get_clock().now().nanoseconds + int(args.timeout * 1e9)
        while not got and node.get_clock().now().nanoseconds < end:
            rclpy.spin_once(node, timeout_sec=0.1)
        if got:
            print(format_status(got[-1]))
        elif args.command == 'status':
            print('no status received within %.1f s' % args.timeout, file=sys.stderr)
            code = 2
    finally:
        node.destroy_node()
        rclpy.shutdown()
    return code


if __name__ == '__main__':
    sys.exit(main())
