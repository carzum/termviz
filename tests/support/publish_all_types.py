"""Publishes every message type that termviz draws, and prints the poses that termviz sends.

Runs on ROS 1 and ROS 2. All data is in the frame `sensor`, which is moved and turned against
`map`. Each `at(x, y)` is the position in `map` where tests/ros_messages.rs expects the drawing.
"""
import math
import struct

from geometry_msgs.msg import Point, Point32, PolygonStamped, Pose, PoseArray, PoseStamped
from geometry_msgs.msg import PoseWithCovarianceStamped, TransformStamped
from nav_msgs.msg import OccupancyGrid, Path
from sensor_msgs.msg import Image, LaserScan, PointCloud2, PointField
from tf2_msgs.msg import TFMessage
from visualization_msgs.msg import Marker, MarkerArray

try:
    import rclpy
    from rclpy.qos import qos_profile_sensor_data

    rclpy.init()
    node = rclpy.create_node("publish_all_types")

    def publisher(msg_type, topic, is_sensor=False):
        # Real sensor drivers often publish as best effort.
        return node.create_publisher(msg_type, topic, qos_profile_sensor_data if is_sensor else 10)

    def subscribe(msg_type, topic, callback):
        node.create_subscription(msg_type, topic, callback, 10)

    def now():
        return node.get_clock().now().to_msg()

    def run(tick):
        node.create_timer(0.2, tick)
        rclpy.spin(node)

except ImportError:
    import rospy

    rospy.init_node("publish_all_types")

    def publisher(msg_type, topic, is_sensor=False):
        return rospy.Publisher(topic, msg_type, queue_size=10)

    def subscribe(msg_type, topic, callback):
        rospy.Subscriber(topic, msg_type, callback)

    def now():
        return rospy.Time.now()

    def run(tick):
        rate = rospy.Rate(5)
        while not rospy.is_shutdown():
            tick()
            rate.sleep()


def at(x, y):
    """Converts a position in `map` to `sensor`, which is at (1, 0) and turned by 90 degrees."""
    return float(y), float(1 - x)


def pose(x, y):
    p = Pose()
    p.position.x, p.position.y = at(x, y)
    p.orientation.w = 1.0
    return p


def stamped(msg):
    msg.header.frame_id = "sensor"
    msg.header.stamp = now()
    return msg


def transform(child, x, yaw):
    t = TransformStamped()
    t.header.frame_id = "map"
    t.header.stamp = now()
    t.child_frame_id = child
    t.transform.translation.x = float(x)
    t.transform.rotation.z = math.sin(yaw / 2)
    t.transform.rotation.w = math.cos(yaw / 2)
    return t


def occupancy_grid():
    msg = OccupancyGrid()
    msg.info.resolution = 0.5
    msg.info.width, msg.info.height = 2, 2
    msg.info.origin = pose(-12, 6)
    msg.data = [100] * 4
    return msg


def scan():
    x, y = at(-4, 6)
    msg = LaserScan()
    msg.angle_min = math.atan2(y, x)
    msg.angle_increment = 0.01
    msg.range_min, msg.range_max = 0.1, 100.0
    msg.ranges = [math.hypot(x, y)] * 3
    return msg


def cloud():
    msg = PointCloud2()
    msg.fields = [
        PointField(name=name, offset=4 * i, datatype=PointField.FLOAT32, count=1)
        for i, name in enumerate(["x", "y", "z", "rgb"])
    ]
    x, y = at(4, 6)
    msg.data = struct.pack("<fff4B", x, y, 0.0, 33, 32, 31, 0)  # blue, green, red
    msg.height, msg.width, msg.point_step, msg.row_step = 1, 1, 16, 16
    return msg


def polygon():
    msg = PolygonStamped()
    corners = [at(11, 5), at(13, 5), at(13, 7), at(11, 7), at(11, 5)]
    msg.polygon.points = [Point32(x=x, y=y, z=0.0) for x, y in corners]
    return msg


def path():
    msg = Path()
    msg.poses = [stamped(PoseStamped(pose=p)) for p in [pose(3, -6), pose(5, -6)]]
    return msg


def marker(x, y, green, blue):
    msg = stamped(Marker())
    msg.type = Marker.LINE_STRIP
    msg.action = Marker.ADD
    msg.pose = pose(x, y)
    msg.scale.x = 0.1
    msg.color.a, msg.color.g, msg.color.b = 1.0, green, blue
    msg.points = [Point(x=-1.0, y=0.0, z=0.0), Point(x=1.0, y=0.0, z=0.0)]
    return msg


def image():
    msg = Image()
    msg.encoding = "bgr8"
    msg.height, msg.width, msg.step = 8, 8, 24
    msg.data = bytes([103, 102, 101] * 64)
    return msg


messages = [
    (publisher(OccupancyGrid, "map"), occupancy_grid),
    (publisher(LaserScan, "scan", True), scan),
    (publisher(PointCloud2, "cloud", True), cloud),
    (publisher(PolygonStamped, "polygon"), polygon),
    (publisher(PoseStamped, "pose"), lambda: PoseStamped(pose=pose(-12, -6))),
    (publisher(PoseArray, "pose_array"), lambda: PoseArray(poses=[pose(-4, -6)])),
    (publisher(Path, "path"), path),
    (publisher(Marker, "marker"), lambda: marker(12, -6, 1.0, 0.0)),
    (publisher(Image, "image", True), image),
]
marker_array = publisher(MarkerArray, "marker_array")
tf = publisher(TFMessage, "/tf")


def tick():
    tf.publish(
        TFMessage(transforms=[transform("base_link", 0, 0), transform("sensor", 1, math.pi / 2)])
    )
    for pub, create in messages:
        pub.publish(stamped(create()))
    marker_array.publish(MarkerArray(markers=[marker(-12, 0, 0.0, 1.0)]))


def report(name, position):
    print("%s x=%.1f" % (name, position.x), flush=True)


subscribe(Pose, "goal", lambda m: report("Pose", m.position))
subscribe(PoseStamped, "goal_stamped", lambda m: report("PoseStamped", m.pose.position))
subscribe(
    PoseWithCovarianceStamped,
    "initialpose",
    lambda m: report("PoseWithCovarianceStamped", m.pose.pose.position),
)
run(tick)
