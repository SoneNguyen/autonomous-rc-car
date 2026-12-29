#!/usr/bin/env python3
"""ROS controller for the interactive Gazebo session. No unbounded run log."""

import json
import math
import queue

from gz.msgs10.boolean_pb2 import Boolean
from gz.msgs10.pose_pb2 import Pose
from gz.msgs10.world_stats_pb2 import WorldStatistics
from gz.transport13 import Node as Transport
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from std_msgs.msg import String

from free_roam import Network


class InteractiveDriver(Node):
    def __init__(self):
        super().__init__("interactive_driver")
        self.network = Network()
        self.network.reset(*self.network.nearest(0, -.30)[:2])
        self.paused = False
        self.destination = None
        self.pose = None
        self.records = {}
        self.contact = False
        self.input = queue.SimpleQueue()
        self.gz = Transport()
        self.feedback = self.gz.advertise("/circuit/pick_state", Pose)
        # Sim-time timers freeze on pause. A guard wakes the same ROS executor
        # for mouse events so only this thread ever updates the route.
        self.wakeup = self.create_guard_condition(self.process_input)
        self.gz.subscribe(WorldStatistics, "/world/obstacle_course/stats", self.stats)
        self.gz.subscribe(Pose, "/circuit/pointer", self.enqueue)
        self.post = None
        self.state = self.create_publisher(String, "/decision/state", 1)
        self.cmd = self.create_publisher(String, "/decision/target_drive", 1)
        self.last_state = ""
        for sensor in ("odometry", "lidar", "contact"):
            self.create_subscription(String, "/decision/evidence/" + sensor,
                                     self.receive, qos_profile_sensor_data)
        self.create_timer(.05, self.tick)

    def receive(self, message):
        row = json.loads(message.data)
        self.records[row["component"]] = row
        if row["component"] == "contact" and row["evidence"]["non_ground_collision"]:
            self.contact = True

    def move(self, name, x, y, yaw, z):
        msg = Pose(name=name)
        msg.position.x, msg.position.y, msg.position.z = x, y, z
        msg.orientation.z, msg.orientation.w = math.sin(yaw/2), math.cos(yaw/2)
        ok, reply = self.gz.request("/world/obstacle_course/set_pose", msg, Pose, Boolean, 500)
        if not ok or not reply.data:
            self.get_logger().warning("Gazebo did not accept placement of " + name)
            return False
        return True

    def stats(self, message):
        self.paused = message.paused

    def enqueue(self, event):
        self.input.put(event)
        self.wakeup.trigger()

    def process_input(self):
        while not self.input.empty():
            self.pointer(self.input.get(), self.pose)

    def pointer(self, event, pose):
        x, y = event.position.x, event.position.y
        if not math.isfinite(x) or not math.isfinite(y):
            return
        if event.name == "drop":
            reply = Pose(name="cancel", id=event.id)
            q = event.orientation
            heading = 2 * math.atan2(q.z, q.w) if q.z or q.w else (pose[2] if pose else 0.)
            landing = x, y, heading
            clear = not self.post or math.dist(self.post, (x, y)) >= .36
            if (self.paused and math.isfinite(heading) and clear
                    and self.network.recovery.on_surface(x, y)
                    and self.move("gazebo_truck", *landing, .068)):
                self.destination = (landing, self.get_clock().now().nanoseconds)
                self.contact = False
                self.pose = landing
                reply.name = "placed"
                reply.position.x, reply.position.y = landing[:2]
                reply.orientation.z = math.sin(landing[2] / 2)
                reply.orientation.w = math.cos(landing[2] / 2)
                self.get_logger().info("Placed at %.2f, %.2f, yaw %.1f deg" %
                                       (*landing[:2], math.degrees(landing[2])))
            self.feedback.publish(reply)
        elif event.name == "barrier":
            if self.post and math.dist((x, y), self.post) < .35:
                if self.move("traffic_barrel", 0., 0., 0., -2.):
                    self.post = None
            elif pose and math.dist(pose[:2], (x, y)) > .65:
                if self.move("traffic_barrel", x, y, 0., .15):
                    self.post = x, y

    def tick(self):
        stamp = self.get_clock().now().nanoseconds
        now = stamp / 1e9
        odom = self.records.get("odometry", {}).get("evidence")
        pose = None
        if odom:
            body = odom["world_pose"]
            pose = (body["x_m"], body["y_m"], body["yaw_rad"])
        self.pose = pose
        fresh = all(key in self.records and self.records[key]["valid"]
                    and 0 <= stamp - self.records[key]["sim_time_ns"] < 250_000_000
                    for key in ("lidar", "odometry", "contact"))
        speed, steering, mode = 0., 0., "WAITING"
        if self.destination:
            # On resume, wait for post-drop odometry and a new scan before driving.
            mode = "PLACING"
            landing, placed = self.destination
            if (fresh and stamp - placed >= 300_000_000
                    and math.dist(pose[:2], landing[:2]) < .25):
                self.network.rejoin()
                self.destination = None
            elif stamp - placed > 2_000_000_000:
                self.get_logger().warning("Placement unconfirmed. Pause and reposition the car.")
                self.contact = True
                self.destination = None
        elif self.contact:
            mode = "CONTACT"
        elif fresh:
            hits = [(p["x_m"], p["y_m"]) for p in
                    self.records["lidar"]["evidence"]["points_base_link"]]
            speed, steering, mode = self.network.target(pose, hits, now, odom["speed_mps"])
        if mode != self.last_state:
            self.get_logger().info("Drive: " + mode)
            self.last_state = mode
        self.state.publish(String(data=json.dumps({"behavior": mode})))
        self.cmd.publish(String(data=json.dumps({
            "speed_mps": speed, "steering_angle_rad": steering,
            "valid_until_ns": stamp + 180_000_000,
        })))


if __name__ == "__main__":
    rclpy.init()
    node = InteractiveDriver()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    except RuntimeError:
        # A pending subscription may be interrupted during ROS shutdown.
        if rclpy.ok():
            raise
    finally:
        node.gz.unsubscribe("/circuit/pointer")
        node.gz.unsubscribe("/world/obstacle_course/stats")
        node.destroy_node()
        rclpy.try_shutdown()
