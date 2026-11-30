"""Operator CLI: choose which person to follow.

    ros2 run uav_perception select_target --id 5        # tracker id shown in /yolo/annotated_image
    ros2 run uav_perception select_target --click 640 360   # image pixel inside the person's box

Publishes to /yolo/select_target, then waits for /yolo/detections to report the enrolled id.
Enrollment still needs a fresh, clean observation of that person; nothing else is enrolled
meanwhile. Exit code 0 = enrolled, 3 = not enrolled within the timeout, 2 = bad arguments.
"""
import argparse
import json
import sys


def build_request(args) -> str:
    if args.id is not None:
        return json.dumps({'track_id': str(args.id)})
    return json.dumps({'x': float(args.click[0]), 'y': float(args.click[1])})


def parse_args(argv):
    ap = argparse.ArgumentParser(description='Select the person to follow')
    g = ap.add_mutually_exclusive_group(required=True)
    g.add_argument('--id', help='tracker id of the person')
    g.add_argument('--click', nargs=2, type=float, metavar=('X', 'Y'),
                   help='image pixel inside the person\'s box')
    ap.add_argument('--timeout', type=float, default=10.0)
    return ap.parse_args(argv)


def main(argv=None):
    args = parse_args(sys.argv[1:] if argv is None else argv)
    import rclpy
    from std_msgs.msg import String
    from vision_msgs.msg import Detection2DArray

    rclpy.init()
    node = rclpy.create_node('select_target_cli')
    try:
        pub = node.create_publisher(String, '/yolo/select_target', 10)
        enrolled = []
        want = None if args.id is None else str(args.id)

        def on_det(msg):
            for det in msg.detections:
                if det.id and det.id != 'None' and (want is None or det.id == want):
                    enrolled.append(det.id)

        node.create_subscription(Detection2DArray, '/yolo/detections', on_det, 10)
        # Wait for the perception node to be listening before sending.
        end = node.get_clock().now().nanoseconds + int(args.timeout * 1e9)
        while pub.get_subscription_count() == 0 and node.get_clock().now().nanoseconds < end:
            rclpy.spin_once(node, timeout_sec=0.1)
        if pub.get_subscription_count() == 0:
            print('yolo_detector is not running (nobody subscribes /yolo/select_target)',
                  file=sys.stderr)
            return 3
        pub.publish(String(data=build_request(args)))
        # Detections published before the request could carry an old id: ignore them.
        enrolled.clear()
        while not enrolled and node.get_clock().now().nanoseconds < end:
            rclpy.spin_once(node, timeout_sec=0.1)
        if enrolled:
            print('enrolled person id %s' % enrolled[-1])
            return 0
        print('requested, but no enrolled target seen within %.1f s '
              '(person not visible, or crop not clean)' % args.timeout, file=sys.stderr)
        return 3
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    sys.exit(main())
