"""Read-only ROS 2 telemetry. This module never creates motion publishers."""
import math
import time
from backends.base import ROS2
from server import Console


class Observer:
    def __init__(self,console):
        self.console=console
        self.last=None
        self.frames={}

    def joints(self,msg):
        values={name:float(v) for name,v in zip(msg.name,msg.position) if math.isfinite(v)}
        if values:
            self.last=time.monotonic()
            self.console.update(status='observing',jointState=values)

    def image(self,name,msg):
        data=bytes(msg.data)
        if not data.startswith(b'\xff\xd8'):
            return
        self.frames[name]=('image/jpeg',data)
        self.console.publish(self.frames.copy())

    def check(self):
        if self.last is None or time.monotonic()-self.last>2:
            self.console.update(status='offline',jointState={})


def monitor(topic,cameras):
    import rclpy
    from rclpy.qos import qos_profile_sensor_data
    from sensor_msgs.msg import JointState, CompressedImage
    rclpy.init(args=[])
    node=rclpy.create_node('mindive_observer')
    console=Console(ROS2,topic)
    observer=Observer(console)
    try:
        node.create_subscription(JointState,topic,observer.joints,qos_profile_sensor_data)
        for i,topic in enumerate(cameras,1):
            node.create_subscription(CompressedImage,topic,
                lambda msg,name=f'camera_{i}':observer.image(name,msg),qos_profile_sensor_data)
        node.create_timer(.5,observer.check)
        with console.serve():
            rclpy.spin(node)
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
