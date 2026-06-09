import rclpy
from rclpy.node import Node
from px4_msgs.msg import OffboardControlMode, TrajectorySetpoint, VehicleCommand

class SquareMission(Node):
    def __init__(self):
        super().__init__('square_mission')

        self.offboard_pub = self.create_publisher(OffboardControlMode, '/fmu/in/offboard_control_mode', 10)
        self.setpoint_pub = self.create_publisher(TrajectorySetpoint, '/fmu/in/trajectory_setpoint', 10)
        self.command_pub  = self.create_publisher(VehicleCommand, '/fmu/in/vehicle_command', 10)

        self.timer   = self.create_timer(0.1, self.timer_callback)
        self.counter = 0
        self.landed  = False

        # Square waypoints (x, y, z) in NED — z negative = up
        self.waypoints = [
            (0.0, 0.0, -5.0),  # takeoff / home
            (5.0, 0.0, -5.0),  # corner 1
            (5.0, 5.0, -5.0),  # corner 2
            (0.0, 5.0, -5.0),  # corner 3
            (0.0, 0.0, -5.0),  # back to home
        ]

    # ── publishers ────────────────────────────────────────────────

    def publish_offboard_control_mode(self):
        msg = OffboardControlMode()
        msg.position     = True
        msg.velocity     = False
        msg.acceleration = False
        msg.attitude     = False
        msg.body_rate    = False
        msg.timestamp    = int(self.get_clock().now().nanoseconds / 1000)
        self.offboard_pub.publish(msg)

    def publish_trajectory_setpoint(self, x, y, z):
        msg = TrajectorySetpoint()
        msg.position = [float(x), float(y), float(z)]
        msg.yaw      = 0.0
        msg.timestamp = int(self.get_clock().now().nanoseconds / 1000)
        self.setpoint_pub.publish(msg)

    def publish_vehicle_command(self, command, param1=0.0, param2=0.0):
        msg = VehicleCommand()
        msg.command          = command
        msg.param1           = float(param1)
        msg.param2           = float(param2)
        msg.target_system    = 1
        msg.target_component = 1
        msg.source_system    = 1
        msg.source_component = 1
        msg.from_external    = True
        msg.timestamp        = int(self.get_clock().now().nanoseconds / 1000)
        self.command_pub.publish(msg)

    # ── commands ──────────────────────────────────────────────────

    def arm(self):
        self.publish_vehicle_command(VehicleCommand.VEHICLE_CMD_COMPONENT_ARM_DISARM, param1=1.0)
        self.get_logger().info("Arm command sent")

    def set_offboard_mode(self):
        self.publish_vehicle_command(VehicleCommand.VEHICLE_CMD_DO_SET_MODE, param1=1.0, param2=6.0)
        self.get_logger().info("Offboard mode command sent")

    def land(self):
        self.publish_vehicle_command(VehicleCommand.VEHICLE_CMD_NAV_LAND)
        self.get_logger().info("Landing command sent")
        self.landed = True

    # ── main loop ─────────────────────────────────────────────────

    def timer_callback(self):
        if self.landed:
            return  # stop doing anything once land is commanded

        self.publish_offboard_control_mode()

        # Phase 1 (0–1 s): stream setpoints so PX4 sees offboard data
        if self.counter < 10:
            self.publish_trajectory_setpoint(*self.waypoints[0])

        # Phase 2 (1 s): switch to offboard mode, then arm
        elif self.counter == 10:
            self.set_offboard_mode()

        elif self.counter == 15:          # small gap — mode confirmed
            self.arm()
            self.publish_trajectory_setpoint(*self.waypoints[0])

        # Phase 3 (1.5–5 s): climb to 5 m and hold
        elif self.counter < 50:
            self.publish_trajectory_setpoint(*self.waypoints[0])

        # Phase 4: fly the square (5 s per leg)
        elif self.counter < 100:
            self.publish_trajectory_setpoint(*self.waypoints[1])

        elif self.counter < 150:
            self.publish_trajectory_setpoint(*self.waypoints[2])

        elif self.counter < 200:
            self.publish_trajectory_setpoint(*self.waypoints[3])

        elif self.counter < 250:
            self.publish_trajectory_setpoint(*self.waypoints[4])

        # Phase 5: land
        elif self.counter == 250:
            self.land()

        self.counter += 1


def main(args=None):
    rclpy.init(args=args)
    node = SquareMission()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()

if __name__ == '__main__':
    main()
