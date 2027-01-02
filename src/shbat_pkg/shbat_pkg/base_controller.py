"""
Base Controller Node for ZLAC8015D Differential Drive Robot

This node provides:
- cmd_vel subscription for velocity commands
- Wheel odometry publication
- TF broadcast (odom -> base_link)
- Motor fault monitoring

Configured for 6.5 inch wheel motors with RS485 Modbus communication.
"""

import rclpy
from rclpy.clock import Clock, ClockType
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, DurabilityPolicy
from geometry_msgs.msg import Twist, TransformStamped
from nav_msgs.msg import Odometry
from std_msgs.msg import Bool
from tf2_ros import TransformBroadcaster
import math
import numpy as np
from .zlac8015d.ZLAC8015D import Controller


class BaseController(Node):
    """
    ROS2 Node for controlling ZLAC8015D dual motor driver.
    
    Implements differential drive kinematics and wheel odometry.
    """
    
    def __init__(self):
        super().__init__('base_controller')
        # Timeouts must survive a change of the computer's clock.
        self.steady = Clock(clock_type=ClockType.STEADY_TIME)
        
        # Declare parameters with defaults for 173mm wheel robot
        self.declare_parameter('port', '/dev/motor')
        self.declare_parameter('baudrate', 115200)
        self.declare_parameter('wheel_radius', 0.0875)  # 175mm diameter / 2 = 87.5mm
        self.declare_parameter('wheel_base', 0.33)  # Distance between wheels in meters
        self.declare_parameter('publish_odom_tf', True)
        self.declare_parameter('odom_frame', 'odom')
        self.declare_parameter('base_frame', 'base_link')
        self.declare_parameter('odom_topic', 'wheel_odom')  # Changed to avoid conflict with EKF
        self.declare_parameter('accel_time_ms', 200)
        self.declare_parameter('decel_time_ms', 500)
        self.declare_parameter('quick_stop_decel_time_ms', 10)
        # The drive's own timeout for when this program or the cable dies.
        self.declare_parameter('driver_offline_time_ms', 1000)
        self.declare_parameter('max_linear_vel', 1.0)  # m/s
        self.declare_parameter('max_angular_vel', 2.0)  # rad/s
        self.declare_parameter('cmd_vel_timeout', 0.5)  # seconds
        self.declare_parameter('odom_rate', 20.0)  # Hz
        # After the quick stop halts the wheels, release motor torque so the
        # robot can be pushed by hand while the E-stop is latched.
        self.declare_parameter('disable_motors_on_estop', True)
        self.declare_parameter('estop_disable_delay', 0.5)  # seconds
        
        # Get parameters
        self.port = self.get_parameter('port').value
        self.baudrate = self.get_parameter('baudrate').value
        self.wheel_radius = self.get_parameter('wheel_radius').value
        self.wheel_base = self.get_parameter('wheel_base').value
        self.publish_odom_tf = self.get_parameter('publish_odom_tf').value
        self.odom_frame = self.get_parameter('odom_frame').value
        self.base_frame = self.get_parameter('base_frame').value
        self.odom_topic = self.get_parameter('odom_topic').value
        self.accel_time = self.get_parameter('accel_time_ms').value
        self.decel_time = self.get_parameter('decel_time_ms').value
        self.quick_stop_decel_time = self.get_parameter(
            'quick_stop_decel_time_ms'
        ).value
        self.driver_offline_time = int(
            self.get_parameter('driver_offline_time_ms').value)
        self.max_linear_vel = self.get_parameter('max_linear_vel').value
        self.max_angular_vel = self.get_parameter('max_angular_vel').value
        self.cmd_vel_timeout = self.get_parameter('cmd_vel_timeout').value
        odom_rate = self.get_parameter('odom_rate').value
        self.disable_motors_on_estop = self.get_parameter(
            'disable_motors_on_estop'
        ).value
        self.estop_disable_delay = self.get_parameter(
            'estop_disable_delay'
        ).value
        self._estop_disable_timer = None
        
        # Initialize motor driver
        self.read_failures = 0
        self.first_read_failure = None
        self.driver = None
        self._init_driver()
        
        # QoS for cmd_vel (best effort for real-time performance)
        cmd_vel_qos = QoSProfile(
            reliability=ReliabilityPolicy.BEST_EFFORT,
            durability=DurabilityPolicy.VOLATILE,
            depth=1
        )
        
        # Subscribers
        self.cmd_vel_sub = self.create_subscription(
            Twist,
            'cmd_vel',
            self.cmd_vel_callback,
            cmd_vel_qos
        )
        
        estop_qos = QoSProfile(
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
            depth=1,
        )

        # Emergency stop subscriber - directly stops motors. Transient-local
        # durability makes a restarted controller receive the current latch.
        self.estop_sub = self.create_subscription(
            Bool,
            'emergency_stop',
            self.emergency_stop_callback,
            estop_qos,
        )
        
        # Publishers
        self.odom_pub = self.create_publisher(Odometry, self.odom_topic, 10)
        self.motor_enabled_pub = self.create_publisher(Bool, 'motor_enabled', 10)
        
        # TF Broadcaster
        self.tf_broadcaster = TransformBroadcaster(self)
        
        # Emergency stop state
        # The persistent operator backend publishes a transient-local `true`
        # before this node is started in remote mode. Keep the legacy default
        # here so established standalone launches retain their behavior.
        self.emergency_stopped = False
        
        # Odometry state
        self.x = 0.0
        self.y = 0.0
        self.th = 0.0
        self.vx = 0.0
        self.vth = 0.0
        self.last_time = self.steady.now()
        self.last_cmd_vel_time = self.steady.now()
        
        # Command velocity (protected by timeout)
        self.target_linear_vel = 0.0
        self.target_angular_vel = 0.0
        
        # Covariance matrices for odometry
        # Diagonal: [x, y, z, roll, pitch, yaw]
        self.pose_covariance = [
            0.01, 0.0, 0.0, 0.0, 0.0, 0.0,
            0.0, 0.01, 0.0, 0.0, 0.0, 0.0,
            0.0, 0.0, 1e6, 0.0, 0.0, 0.0,  # z is unknown
            0.0, 0.0, 0.0, 1e6, 0.0, 0.0,  # roll is unknown
            0.0, 0.0, 0.0, 0.0, 1e6, 0.0,  # pitch is unknown
            0.0, 0.0, 0.0, 0.0, 0.0, 0.03  # yaw
        ]
        
        # Twist covariance: [vx, vy, vz, wx, wy, wz]
        self.twist_covariance = [
            0.01, 0.0, 0.0, 0.0, 0.0, 0.0,
            0.0, 1e6, 0.0, 0.0, 0.0, 0.0,  # vy is unknown (diff drive)
            0.0, 0.0, 1e6, 0.0, 0.0, 0.0,  # vz is unknown
            0.0, 0.0, 0.0, 1e6, 0.0, 0.0,  # wx is unknown
            0.0, 0.0, 0.0, 0.0, 1e6, 0.0,  # wy is unknown
            0.0, 0.0, 0.0, 0.0, 0.0, 0.01  # wz
        ]
        
        # Timers
        odom_period = 1.0 / odom_rate
        self.odom_timer = self.create_timer(odom_period, self.update_odom, clock=self.steady)
        self.watchdog_timer = self.create_timer(0.1, self.watchdog_callback, clock=self.steady)
        self.fault_timer = self.create_timer(1.0, self.check_faults, clock=self.steady)
        self.reconnect_timer = self.create_timer(3.0, self.reconnect, clock=self.steady)
        
        self.get_logger().info(
            f'BaseController initialized:\n'
            f'  Port: {self.port}\n'
            f'  Wheel radius: {self.wheel_radius:.4f} m\n'
            f'  Wheel base: {self.wheel_base:.3f} m\n'
            f'  Odom topic: {self.odom_topic}\n'
            f'  Odom rate: {odom_rate} Hz'
        )

    def _init_driver(self):
        """Initialize the ZLAC8015D motor driver."""
        try:
            self.driver = Controller(port=self.port, baudrate=self.baudrate)
            
            # Update driver with wheel parameters
            self.driver.R_Wheel = self.wheel_radius
            self.driver.travel_in_one_rev = 2 * np.pi * self.wheel_radius
            
            # Configure driver
            self._require_modbus_success(
                self.driver.disable_motor(), 'disable motors'
            )
            self._require_modbus_success(
                self.driver.clear_alarm(), 'clear motor alarms'
            )
            self._require_modbus_success(
                self.driver.set_mode(3), 'select velocity mode'
            )
            self._require_modbus_success(
                self.driver.set_accel_time(
                    self.accel_time, self.accel_time
                ),
                'set acceleration time',
            )
            self._require_modbus_success(
                self.driver.set_decel_time(
                    self.decel_time, self.decel_time
                ),
                'set deceleration time',
            )
            self._require_modbus_success(
                self.driver.set_quick_stop_mode(6),
                'select dedicated quick-stop deceleration',
            )
            self._require_modbus_success(
                self.driver.set_quick_stop_decel_time(
                    self.quick_stop_decel_time,
                    self.quick_stop_decel_time,
                ),
                'set quick-stop deceleration time',
            )
            self._set_offline_time()
            actual_accel = self.driver.get_accel_time()
            actual_decel = self.driver.get_decel_time()
            actual_quick_stop_mode = self.driver.get_quick_stop_mode()
            actual_quick_stop_decel = (
                self.driver.get_quick_stop_decel_time()
            )
            expected_accel = (int(self.accel_time), int(self.accel_time))
            expected_decel = (int(self.decel_time), int(self.decel_time))
            expected_quick_stop_decel = (
                int(self.quick_stop_decel_time),
                int(self.quick_stop_decel_time),
            )
            if actual_accel != expected_accel:
                raise IOError(
                    f'acceleration readback {actual_accel} ms does not match '
                    f'requested {expected_accel} ms'
                )
            if actual_decel != expected_decel:
                raise IOError(
                    f'deceleration readback {actual_decel} ms does not match '
                    f'requested {expected_decel} ms'
                )
            if actual_quick_stop_mode != 6:
                raise IOError(
                    f'quick-stop mode readback {actual_quick_stop_mode} does '
                    'not match requested mode 6'
                )
            if actual_quick_stop_decel != expected_quick_stop_decel:
                raise IOError(
                    'quick-stop deceleration readback '
                    f'{actual_quick_stop_decel} ms does not match requested '
                    f'{expected_quick_stop_decel} ms'
                )
            self._require_modbus_success(
                self.driver.enable_motor(), 'enable motors'
            )
            self.driver.reset_encoder()  # Reset odometry tracking
            
            self.get_logger().info(
                f'ZLAC8015D driver initialized on {self.port}; '
                f'accel={actual_accel} ms, decel={actual_decel} ms, '
                f'quick_stop={actual_quick_stop_decel} ms'
            )
            
        except Exception as e:
            self.get_logger().error(f'Failed to initialize ZLAC8015D driver: {e}')
            if self.driver is not None:
                self.driver.close()
            self.driver = None

    def _set_offline_time(self):
        """Set the drive's own lost-link timeout; warn if it is not taken."""
        try:
            before = self.driver.get_offline_time()
            if before != self.driver_offline_time:
                self._require_modbus_success(
                    self.driver.set_offline_time(self.driver_offline_time),
                    'set communication offline time',
                )
            actual = self.driver.get_offline_time()
            if actual != self.driver_offline_time:
                raise IOError(f'readback is {actual} ms')
            self.get_logger().info(
                f'Drive offline time: {actual} ms (was {before} ms)')
        except Exception as error:
            self.get_logger().error(
                'The drive did not accept its offline time; do not rely on '
                f'the wheels stopping if this program dies: {error}')

    def reconnect(self):
        """Reopen the motor link after a failed start or a lost cable."""
        if self.driver is not None:
            return
        self.target_linear_vel = 0.0
        self.target_angular_vel = 0.0
        self._init_driver()
        if self.driver is None:
            return
        self.read_failures = 0
        self.last_time = self.steady.now()
        if self.emergency_stopped:
            self.stop_motors()
            try:
                self.driver.disable_motor()
            except Exception as error:
                self.get_logger().error(
                    f'Could not release motors after reconnect: {error}')

    def _read_failed(self, error):
        """Count failed wheel readings; drop the link once it is dead."""
        now = self.steady.now()
        self.read_failures += 1
        if self.read_failures == 1:
            self.first_read_failure = now
            self.get_logger().warn(f'Motor driver did not answer: {error}')
        # One failed read can itself take seconds, so count and time it.
        failing_for = (now - self.first_read_failure).nanoseconds / 1e9
        if self.read_failures < 3 or failing_for < 2.0:
            return
        self.get_logger().error(
            'Motor link lost; stopping and trying to reconnect')
        try:
            self.driver.set_rpm(0, 0)
        except Exception:  # noqa: B902 - the link is probably gone already
            pass
        try:
            self.driver.close()
        except Exception:  # noqa: B902
            pass
        self.driver = None

    @staticmethod
    def _require_modbus_success(response, operation):
        """Fail initialization when the motor driver rejects a write."""
        if response is None:
            raise IOError(f'No Modbus response while trying to {operation}')
        if hasattr(response, 'isError') and response.isError():
            raise IOError(f'Modbus rejected request to {operation}: {response}')

    def emergency_stop_callback(self, msg: Bool):
        """
        Handle emergency stop requests.
        
        When activated, immediately stops motors and ignores cmd_vel until cleared.
        """
        if msg.data and not self.emergency_stopped:
            self.emergency_stopped = True
            self.get_logger().warn('EMERGENCY STOP ACTIVATED - motors stopped!')
            self.stop_motors()
            if getattr(self, 'disable_motors_on_estop', False):
                # Disabling immediately would let the robot coast. Release
                # torque only after the 10 ms quick stop has halted it.
                self._estop_disable_timer = self.create_timer(
                    self.estop_disable_delay,
                    self._disable_motors_after_estop,
                )
        elif not msg.data and self.emergency_stopped:
            timer = getattr(self, '_estop_disable_timer', None)
            if timer is not None:
                self.destroy_timer(timer)
                self._estop_disable_timer = None
            try:
                # Quick stop may retain the previous target registers. Write a
                # zero target while quick stop is still active so clearing it
                # cannot resume the command that was active when it was pressed.
                self._require_modbus_success(
                    self.driver.set_rpm(0, 0),
                    'zero targets before clearing E-stop',
                )
                self._require_modbus_success(
                    self.driver.clear_alarm(),
                    'clear quick-stop state',
                )
                self._require_modbus_success(
                    self.driver.enable_motor(),
                    'enable motors after clearing E-stop',
                )
            except Exception as error:
                self.get_logger().error(
                    f'Failed to clear motor quick-stop state: {error}'
                )
                return
            self.last_cmd_vel_time = self.steady.now()
            self.emergency_stopped = False
            self.get_logger().info('Emergency stop cleared - motors enabled')
    
    def _disable_motors_after_estop(self):
        """Release motor torque once the E-stop quick stop has finished."""
        timer = self._estop_disable_timer
        self._estop_disable_timer = None
        if timer is not None:
            self.destroy_timer(timer)
        if not self.emergency_stopped or not self.driver:
            return
        try:
            self._require_modbus_success(
                self.driver.disable_motor(),
                'disable motors after E-stop',
            )
        except Exception as error:
            # The quick-stop state still holds the wheels at zero.
            self.get_logger().error(
                f'Failed to disable motors after E-stop: {error}'
            )
            return
        self.get_logger().warn(
            'E-stop: motors disabled (wheels free); clear E-stop to re-enable'
        )

    def stop_motors(self):
        """Stop both motors with the dedicated ZLAC quick-stop profile."""
        self.target_linear_vel = 0.0
        self.target_angular_vel = 0.0
        if self.driver:
            try:
                # Clear the retained target first, then invoke control word
                # 0x05. A failed target write must not prevent the independent
                # quick-stop command from being attempted.
                self._require_modbus_success(
                    self.driver.set_rpm(0, 0),
                    'zero targets for E-stop',
                )
            except Exception as error:
                self.get_logger().error(
                    f'Failed to zero targets for E-stop: {error}'
                )
            try:
                self._require_modbus_success(
                    self.driver.emergency_stop(),
                    'quick-stop motors',
                )
            except Exception as error:
                self.get_logger().error(f'Failed to quick-stop motors: {error}')
                try:
                    self.driver.disable_motor()
                except Exception:
                    pass

    def cmd_vel_callback(self, msg: Twist):
        """
        Handle incoming velocity commands.
        
        Converts twist message to differential drive wheel velocities.
        """
        if not self.driver:
            return
        
        # If emergency stopped, ignore velocity commands
        if self.emergency_stopped:
            return
        
        # Update last command time
        self.last_cmd_vel_time = self.steady.now()
        
        # Clamp velocities to limits
        v = max(-self.max_linear_vel, min(self.max_linear_vel, msg.linear.x))
        w = max(-self.max_angular_vel, min(self.max_angular_vel, msg.angular.z))
        
        self.target_linear_vel = v
        self.target_angular_vel = w
        
        # Differential drive kinematics: convert (v, w) to wheel velocities
        v_left = v - (w * self.wheel_base / 2.0)
        v_right = v + (w * self.wheel_base / 2.0)
        
        try:
            # Use set_velocity method which handles motor direction internally
            self.driver.set_velocity(v_left, v_right)
        except Exception as e:
            self.get_logger().warn(f'Failed to set velocity: {e}')

    def watchdog_callback(self):
        """
        Safety watchdog - stops motors if no cmd_vel received.
        """
        if not self.driver:
            return
        
        current_time = self.steady.now()
        dt = (current_time - self.last_cmd_vel_time).nanoseconds / 1e9
        
        if dt > self.cmd_vel_timeout:
            if self.target_linear_vel != 0.0 or self.target_angular_vel != 0.0:
                self.get_logger().debug('cmd_vel timeout - stopping motors')
                try:
                    self._require_modbus_success(
                        self.driver.set_rpm(0, 0), 'stop after timeout')
                except Exception as error:
                    # Keep the targets so the next tick tries again.
                    self.get_logger().error(f'Watchdog stop failed: {error}')
                    return
                self.target_linear_vel = 0.0
                self.target_angular_vel = 0.0

    def check_faults(self):
        """
        Periodically check for motor faults.
        """
        if not self.driver:
            self.motor_enabled_pub.publish(Bool(data=False))
            return
        
        try:
            (l_fault, l_code), (r_fault, r_code) = self.driver.get_fault_code()
            
            if l_fault:
                self.get_logger().warn(
                    f'Left motor fault: {self.driver.get_fault_string(l_code)}'
                )
            if r_fault:
                self.get_logger().warn(
                    f'Right motor fault: {self.driver.get_fault_string(r_code)}'
                )
                
            # Publish motor enabled status
            enabled_msg = Bool()
            enabled_msg.data = not (l_fault or r_fault)
            self.motor_enabled_pub.publish(enabled_msg)
            
        except Exception as e:
            self.get_logger().warn(f'Motor fault check failed: {e}')
            self.motor_enabled_pub.publish(Bool(data=False))

    def update_odom(self):
        """
        Update and publish odometry from wheel encoders.
        
        Uses velocity feedback from motors to compute position.
        """
        if not self.driver:
            return

        try:
            # Get wheel velocities from motor driver
            v_left, v_right = self.driver.get_linear_velocities()
        except Exception as e:
            self._read_failed(e)
            return
        self.read_failures = 0

        current_time = self.steady.now()
        dt = (current_time - self.last_time).nanoseconds / 1e9
        self.last_time = current_time
        
        # Prevent division issues with very small dt
        if dt < 0.001:
            return

        # Differential drive kinematics: compute robot velocities
        self.vx = (v_right + v_left) / 2.0
        self.vth = (v_right - v_left) / self.wheel_base

        # Integrate position
        delta_th = self.vth * dt
        delta_x = self.vx * math.cos(self.th + delta_th / 2.0) * dt
        delta_y = self.vx * math.sin(self.th + delta_th / 2.0) * dt

        self.x += delta_x
        self.y += delta_y
        self.th += delta_th
        
        # Normalize theta to [-pi, pi]
        self.th = math.atan2(math.sin(self.th), math.cos(self.th))

        # Convert orientation to quaternion
        q = self.quaternion_from_euler(0.0, 0.0, self.th)

        # Publish TF transform
        if self.publish_odom_tf:
            t = TransformStamped()
            t.header.stamp = self.get_clock().now().to_msg()
            t.header.frame_id = self.odom_frame
            t.child_frame_id = self.base_frame
            t.transform.translation.x = self.x
            t.transform.translation.y = self.y
            t.transform.translation.z = 0.0
            t.transform.rotation.x = q[0]
            t.transform.rotation.y = q[1]
            t.transform.rotation.z = q[2]
            t.transform.rotation.w = q[3]
            self.tf_broadcaster.sendTransform(t)

        # Publish Odometry message
        odom = Odometry()
        odom.header.stamp = self.get_clock().now().to_msg()
        odom.header.frame_id = self.odom_frame
        odom.child_frame_id = self.base_frame
        
        # Pose
        odom.pose.pose.position.x = self.x
        odom.pose.pose.position.y = self.y
        odom.pose.pose.position.z = 0.0
        odom.pose.pose.orientation.x = q[0]
        odom.pose.pose.orientation.y = q[1]
        odom.pose.pose.orientation.z = q[2]
        odom.pose.pose.orientation.w = q[3]
        odom.pose.covariance = self.pose_covariance
        
        # Twist (in child_frame_id = base_link)
        odom.twist.twist.linear.x = self.vx
        odom.twist.twist.linear.y = 0.0  # Differential drive cannot move sideways
        odom.twist.twist.linear.z = 0.0
        odom.twist.twist.angular.x = 0.0
        odom.twist.twist.angular.y = 0.0
        odom.twist.twist.angular.z = self.vth
        odom.twist.covariance = self.twist_covariance
        
        self.odom_pub.publish(odom)

    def quaternion_from_euler(self, roll, pitch, yaw):
        """Convert Euler angles to quaternion [x, y, z, w]."""
        cy = math.cos(yaw * 0.5)
        sy = math.sin(yaw * 0.5)
        cp = math.cos(pitch * 0.5)
        sp = math.sin(pitch * 0.5)
        cr = math.cos(roll * 0.5)
        sr = math.sin(roll * 0.5)

        qx = sr * cp * cy - cr * sp * sy
        qy = cr * sp * cy + sr * cp * sy
        qz = cr * cp * sy - sr * sp * cy
        qw = cr * cp * cy + sr * sp * sy
        
        return [qx, qy, qz, qw]

    def reset_odometry(self):
        """Reset odometry to origin."""
        self.x = 0.0
        self.y = 0.0
        self.th = 0.0
        self.vx = 0.0
        self.vth = 0.0
        if self.driver:
            self.driver.reset_encoder()
        self.get_logger().info('Odometry reset to origin')

    def destroy_node(self):
        """Clean shutdown."""
        self.get_logger().info('Shutting down BaseController...')
        if self.driver:
            try:
                self.driver.set_rpm(0, 0)
                self.driver.disable_motor()
                self.driver.close()
            except:
                pass
        super().destroy_node()


def main(args=None):
    rclpy.init(args=args)
    
    node = BaseController()
    
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
