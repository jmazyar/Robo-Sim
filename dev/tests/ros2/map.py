"""A robot that sends its map once, as Nav2's map_server does: ROS keeps it
for anyone who comes later (transient local)."""
import rclpy
from nav_msgs.msg import OccupancyGrid
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy

rclpy.init()
node = Node("map_once")
kept = QoSProfile(
    depth=1,
    durability=DurabilityPolicy.TRANSIENT_LOCAL,
    reliability=ReliabilityPolicy.RELIABLE,
)
send = node.create_publisher(OccupancyGrid, "map", kept)
grid = OccupancyGrid()
grid.header.frame_id = "map"
grid.info.resolution = 0.05
grid.info.width, grid.info.height = 40, 30
grid.info.origin.orientation.w = 1.0
# A room of 2 m x 1.5 m.
grid.data = [
    100 if x in (0, 39) or y in (0, 29) else 0 for y in range(30) for x in range(40)
]
send.publish(grid)
print("map sent once", flush=True)
rclpy.spin(node)
