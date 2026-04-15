
import rclpy
import math
import time

from geometry_msgs.msg import Twist, Vector3, Quaternion, Point, TransformStamped
from nav_msgs.msg import Odometry
from sensor_msgs.msg import Imu, LaserScan
from tf_transformations import quaternion_from_euler
from tf2_ros import TransformBroadcaster, StaticTransformBroadcaster

# ── Robot geometry (metres / radians) ──────────────────────────────────────────
WHEEL_RADIUS        = 0.088          # metres
WHEELBASE           = 0.5898         # front-to-rear axle distance
TRACK_WIDTH         = 0.6934         # left-to-right wheel distance
MAX_STEER_ANGLE     = 1.0            # rad  (~57°)
CORNER_RADIUS       = math.sqrt((WHEELBASE / 2) ** 2 + (TRACK_WIDTH / 2) ** 2)


def _clamp(value: float, lo: float, hi: float) -> float:
    return max(lo, min(hi, value))


def _compute_4ws(v: float, w: float):
    """
    4-Wheel Steering (4WS) with Ackermann geometry.

    Returns (drive_vel_rad_s, front_left_rad, front_right_rad,
             rear_left_rad,  rear_right_rad)

    Convention (matches URDF joint positions):
        steer1 = front-right,  steer2 = rear-right
        steer3 = front-left,   steer4 = rear-left
    Positive w = turn left (CCW from above).
    """
    eps = 1e-4

    if abs(v) > eps:
        # ── Normal driving: Ackermann 4WS ─────────────────────────────────────
        # Turning radius to the mid-point of the rover
        R = v / w if abs(w) > eps else float('inf')

        half_wb = WHEELBASE / 2.0
        half_tw = TRACK_WIDTH / 2.0

        if math.isinf(R):
            # Straight line
            fl = fr = rl = rr = 0.0
        else:
            # Front axle steers +θ, rear axle steers −θ (counter-steering 4WS)
            # Each axle contributes half the wheelbase to the turn.
            # Inner / outer corners get correct Ackermann angles.
            R_front = R - half_wb         # radius at front axle centre
            R_rear  = R + half_wb         # radius at rear  axle centre

            if abs(R_front) > eps:
                fl = math.atan((R_front - half_tw) / abs(R_front))
                fr = math.atan((R_front + half_tw) / abs(R_front))
                if R_front < 0:
                    fl, fr = -fl, -fr
            else:
                fl = fr = math.copysign(MAX_STEER_ANGLE, w)

            if abs(R_rear) > eps:
                rl = -math.atan((R_rear - half_tw) / abs(R_rear))
                rr = -math.atan((R_rear + half_tw) / abs(R_rear))
                if R_rear < 0:
                    rl, rr = -rl, -rr
            else:
                rl = rr = -math.copysign(MAX_STEER_ANGLE, w)

            # Sign of w determines turn direction
            if w < 0:
                fl, fr, rl, rr = -fr, -fl, -rr, -rl

        fl = _clamp(fl, -MAX_STEER_ANGLE, MAX_STEER_ANGLE)
        fr = _clamp(fr, -MAX_STEER_ANGLE, MAX_STEER_ANGLE)
        rl = _clamp(rl, -MAX_STEER_ANGLE, MAX_STEER_ANGLE)
        rr = _clamp(rr, -MAX_STEER_ANGLE, MAX_STEER_ANGLE)
        drive_vel = v / WHEEL_RADIUS

    else:
        # ── In-place rotation (v ≈ 0) ─────────────────────────────────────────
        # All 4 wheels point tangentially (±45°); all spin at equal speed.
        if abs(w) > eps:
            steer = math.copysign(math.pi / 4.0, w)
            fl =  steer      # front-left
            fr = -steer      # front-right
            rl = -steer      # rear-left
            rr =  steer      # rear-right
            drive_vel = w * CORNER_RADIUS / WHEEL_RADIUS
        else:
            fl = fr = rl = rr = drive_vel = 0.0

    return drive_vel, fl, fr, rl, rr


class MyRobotDriver:

    def init(self, webots_node, properties):
        self.__robot = webots_node.robot
        timestep = int(self.__robot.getBasicTimeStep())

        # ── Drive motors ───────────────────────────────────────────────────────
        # Mapping: steer1/wheel1 = front-right,  steer2/wheel2 = rear-right
        #          steer3/wheel3 = front-left,   steer4/wheel4 = rear-left
        self.__wheel_fr = self.__robot.getDevice('wheel1_joint')
        self.__wheel_rr = self.__robot.getDevice('wheel2_joint')
        self.__wheel_fl = self.__robot.getDevice('wheel3_joint')
        self.__wheel_rl = self.__robot.getDevice('wheel4_joint')   # FIX: was 'wheel_joint'

        for motor, name in [(self.__wheel_fr, 'wheel1_joint'),
                            (self.__wheel_rr, 'wheel2_joint'),
                            (self.__wheel_fl, 'wheel3_joint'),
                            (self.__wheel_rl, 'wheel4_joint')]:
            if motor:
                motor.setPosition(float('inf'))
                motor.setVelocity(0.0)
            else:
                print(f'WARNING: drive motor not found: {name}')

        # ── Steering motors ────────────────────────────────────────────────────
        self.__steer_fr = self.__robot.getDevice('steering1_joint')
        self.__steer_rr = self.__robot.getDevice('steering2_joint')
        self.__steer_fl = self.__robot.getDevice('steering3_joint')
        self.__steer_rl = self.__robot.getDevice('steering4_joint')

        for steer, name in [(self.__steer_fr, 'steering1_joint'),
                            (self.__steer_rr, 'steering2_joint'),
                            (self.__steer_fl, 'steering3_joint'),
                            (self.__steer_rl, 'steering4_joint')]:
            if steer:
                steer.setPosition(0.0)
            else:
                print(f'WARNING: steering motor not found: {name}')

        # ── Sensors ────────────────────────────────────────────────────────────
        self.imu   = self.__robot.getDevice('imu inertial_unit')
        self.gyro  = self.__robot.getDevice('imu gyro')
        self.accel = self.__robot.getDevice('imu accelerometer')
        self.lidar = self.__robot.getDevice('laser')

        for dev, label in [(self.imu,   'InertialUnit'),
                           (self.gyro,  'Gyro'),
                           (self.accel, 'Accelerometer'),
                           (self.lidar, 'LiDAR')]:
            if dev:
                dev.enable(timestep)
                print(f'{label}: enabled')
            else:
                print(f'WARNING: {label} not found')

        # Wheel encoders (odometry cross-check)
        self.enc_fr = self.__robot.getDevice('wheel1_joint_sensor')
        self.enc_fl = self.__robot.getDevice('wheel3_joint_sensor')
        if self.enc_fr: self.enc_fr.enable(timestep)
        if self.enc_fl: self.enc_fl.enable(timestep)

        # ── State ──────────────────────────────────────────────────────────────
        self.x     = 0.0
        self.y     = 0.0
        self.theta = 0.0
        self.last_time     = time.time()
        self.__target_twist = Twist()

        # ── ROS 2 ──────────────────────────────────────────────────────────────
        rclpy.init(args=None)
        self.__node = rclpy.create_node('my_robot_driver')

        self.__node.create_subscription(
            Twist, 'cmd_vel', self.__cmd_vel_callback, 1)

        self.__odom_pub  = self.__node.create_publisher(Odometry,   'odom',     10)
        self.__imu_pub   = self.__node.create_publisher(Imu,        'imu/data', 10)
        self.__lidar_pub = self.__node.create_publisher(LaserScan,  'scan',     10)

        self.__tf_broadcaster        = TransformBroadcaster(self.__node)
        self.__static_tf_broadcaster = StaticTransformBroadcaster(self.__node)
        self.__publish_static_transforms()

        log = self.__node.get_logger().info
        log('=== MyRobotDriver READY ===')
        log('Drive:    wheel1(FR) wheel2(RR) wheel3(FL) wheel4(RL)')
        log('Steering: steering1(FR) steering2(RR) steering3(FL) steering4(RL)')
        log('Topics:   /cmd_vel → /odom /imu/data /scan')

    # ── Static TF ──────────────────────────────────────────────────────────────

    def __publish_static_transforms(self):
        now = self.__node.get_clock().now().to_msg()
        tfs = []

        for child, tx, ty, tz in [('lidar_link', 0.0, 0.0, 0.2),
                                   ('imu_link',   0.0, 0.0, 0.1)]:
            t = TransformStamped()
            t.header.stamp        = now
            t.header.frame_id     = 'base_link'
            t.child_frame_id      = child
            t.transform.translation.x = tx
            t.transform.translation.y = ty
            t.transform.translation.z = tz
            t.transform.rotation.w    = 1.0
            tfs.append(t)

        self.__static_tf_broadcaster.sendTransform(tfs)
        self.__node.get_logger().info(
            'Static TFs: base_link → lidar_link, imu_link')

    # ── Callbacks ──────────────────────────────────────────────────────────────

    def __cmd_vel_callback(self, twist):
        self.__target_twist = twist

    # ── Main step (called every simulation step) ───────────────────────────────

    def step(self):
        rclpy.spin_once(self.__node, timeout_sec=0)

        v = self.__target_twist.linear.x
        w = self.__target_twist.angular.z

        # ── Compute 4WS kinematics ─────────────────────────────────────────────
        drive_vel, fl_steer, fr_steer, rl_steer, rr_steer = _compute_4ws(v, w)

        # Drive velocities
        # Axis directions from URDF:
        #   wheel1 (+Y axis): positive vel = forward for right-side
        #   wheel2 (+Y axis): negative vel = forward for left-side
        #   wheel3 (-Y axis): negative vel = forward for right-side (−(−Y)=+Y)
        #   wheel4 (-Y axis): positive vel = forward for left-side  (−(−Y)=+Y)  wait
        # Actually:
        #   FR (wheel1, axis +Y): +drive_vel → forward
        #   RR (wheel2, axis +Y): -drive_vel → forward
        #   FL (wheel3, axis -Y): -drive_vel → forward  (neg axis, neg vel = +)
        #   RL (wheel4, axis -Y): +drive_vel → forward  (neg axis, pos vel = -)
        # Wait that's inconsistent. Let me use the original sign convention which was
        # empirically determined for the SolidWorks mesh orientations:
        #   wheel1 = +drive_vel, wheel2 = -drive_vel, wheel3 = -drive_vel, wheel4 = +drive_vel
        if self.__wheel_fr: self.__wheel_fr.setVelocity( drive_vel)   # FR, axis +Y
        if self.__wheel_rr: self.__wheel_rr.setVelocity(-drive_vel)   # RR, axis +Y
        if self.__wheel_fl: self.__wheel_fl.setVelocity(-drive_vel)   # FL, axis -Y
        if self.__wheel_rl: self.__wheel_rl.setVelocity( drive_vel)   # RL, axis -Y

        # Steering angles (4WS: front and rear counter-steer)
        if self.__steer_fr: self.__steer_fr.setPosition(fr_steer)
        if self.__steer_rr: self.__steer_rr.setPosition(rr_steer)
        if self.__steer_fl: self.__steer_fl.setPosition(fl_steer)
        if self.__steer_rl: self.__steer_rl.setPosition(rl_steer)

        # ── Dead-reckoning odometry ────────────────────────────────────────────
        current_time = time.time()
        dt = current_time - self.last_time
        self.last_time = current_time

        self.theta += w * dt
        self.x     += v * math.cos(self.theta) * dt
        self.y     += v * math.sin(self.theta) * dt

        q = quaternion_from_euler(0, 0, self.theta)
        now = self.__node.get_clock().now().to_msg()

        # Odometry message
        odom = Odometry()
        odom.header.stamp    = now
        odom.header.frame_id = 'odom'
        odom.child_frame_id  = 'base_link'
        odom.pose.pose.position    = Point(x=self.x, y=self.y, z=0.0)
        odom.pose.pose.orientation = Quaternion(x=q[0], y=q[1], z=q[2], w=q[3])
        odom.twist.twist.linear    = Vector3(x=v,   y=0.0, z=0.0)
        odom.twist.twist.angular   = Vector3(x=0.0, y=0.0, z=w)
        self.__odom_pub.publish(odom)

        # odom → base_link TF
        tf_odom = TransformStamped()
        tf_odom.header.stamp    = now
        tf_odom.header.frame_id = 'odom'
        tf_odom.child_frame_id  = 'base_link'
        tf_odom.transform.translation.x = self.x
        tf_odom.transform.translation.y = self.y
        tf_odom.transform.translation.z = 0.0
        tf_odom.transform.rotation = Quaternion(x=q[0], y=q[1], z=q[2], w=q[3])
        self.__tf_broadcaster.sendTransform(tf_odom)

        # ── IMU ────────────────────────────────────────────────────────────────
        if self.imu:
            imu_msg = Imu()
            imu_msg.header.stamp    = now
            imu_msg.header.frame_id = 'imu_link'

            roll, pitch, yaw = self.imu.getRollPitchYaw()
            q_imu = quaternion_from_euler(roll, pitch, yaw)
            imu_msg.orientation = Quaternion(
                x=q_imu[0], y=q_imu[1], z=q_imu[2], w=q_imu[3])
            # Covariance: diagonal with small uncertainty
            imu_msg.orientation_covariance    = [1e-6, 0, 0,  0, 1e-6, 0,  0, 0, 1e-6]
            imu_msg.angular_velocity_covariance    = [1e-6, 0, 0,  0, 1e-6, 0,  0, 0, 1e-6]
            imu_msg.linear_acceleration_covariance = [1e-4, 0, 0,  0, 1e-4, 0,  0, 0, 1e-4]

            if self.gyro:
                av = self.gyro.getValues()
                imu_msg.angular_velocity = Vector3(x=av[0], y=av[1], z=av[2])

            if self.accel:
                la = self.accel.getValues()
                imu_msg.linear_acceleration = Vector3(x=la[0], y=la[1], z=la[2])

            self.__imu_pub.publish(imu_msg)

        # ── LiDAR ──────────────────────────────────────────────────────────────
        if self.lidar:
            ranges = self.lidar.getRangeImage()
            if ranges:
                scan = LaserScan()
                scan.header.stamp    = now
                scan.header.frame_id = 'lidar_link'

                n = len(ranges)
                scan.angle_min       = -math.pi
                scan.angle_max       =  math.pi
                scan.angle_increment = (2.0 * math.pi) / n
                scan.time_increment  = 0.0
                scan.scan_time       = float(self.__robot.getBasicTimeStep()) / 1000.0
                scan.range_min       = 0.05
                scan.range_max       = 10.0

                clean = []
                for r in ranges:
                    if math.isnan(r) or math.isinf(r) or r > scan.range_max:
                        clean.append(scan.range_max)
                    elif r < scan.range_min:
                        clean.append(scan.range_min)
                    else:
                        clean.append(float(r))
                scan.ranges = clean
                self.__lidar_pub.publish(scan)