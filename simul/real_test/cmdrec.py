import sys, rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist
from rclpy.parameter import Parameter
rclpy.init(); n = Node('cmdrec', parameter_overrides=[Parameter('use_sim_time', value=True)])
f = open(sys.argv[1], 'w')
def cb(m):
    f.write(f'{n.get_clock().now().nanoseconds*1e-9:.2f},{m.linear.x:.3f},{m.angular.z:.3f}\n'); f.flush()
n.create_subscription(Twist, '/cmd_vel', cb, 10); rclpy.spin(n)
