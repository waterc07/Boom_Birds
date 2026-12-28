"""ROS 2 航点适配。各驱动须将采样时刻映射到同一 ROS 时钟。"""
from collections import deque
import time

import numpy as np
from scipy.spatial.transform import Rotation

from perception.rmuc2027_tof_input import TofFrame
from onboard.rmuc2027_output import NED_TO_ENU, FRD_TO_FLU, OutputGate, openOutput


def stamp(msg):
    return msg.header.stamp.sec + 1.e-9*msg.header.stamp.nanosec


def px4Attitude(q):
    # MAVROS ENU/FLU -> PX4 NED/FRD。两次坐标变换都作用在旋转矩阵上。
    values = np.array([q.x,q.y,q.z,q.w])
    if not abs(np.linalg.norm(values)-1.) <= .01:
        raise ValueError('invalid attitude quaternion')
    matrix = NED_TO_ENU.T @ Rotation.from_quat(values).as_matrix() @ FRD_TO_FLU
    return np.roll(Rotation.from_matrix(matrix).as_quat(), 1)


class Measurements:
    def __init__(self, stream, output=None):
        self.output = output
        self.stream = stream
        self.imu = deque(maxlen=200)
        self.attitudes = deque(maxlen=20)
        self.state = self.front = self.tag = self.tof = self.distance = None
        self.extended = None
        self.reason = 'waiting for flow'

    def tick(self, msg, now):
        t = stamp(msg)
        if msg.header.frame_id != 'flow_frd' or not 0. <= now-t <= .15:
            self.reason = 'flow frame or timestamp'
            return
        state = self.state
        if state is None or not state.connected or not 0. <= now-stamp(state) <= 2.:
            self.reason = 'missing PX4 heartbeat'
            return
        if not self.attitudes or not self.distance:
            self.reason = 'missing attitude or range'
            return
        att = min(self.attitudes, key=lambda a: abs(t-stamp(a)))
        sample = self.distance
        imu = [row for row in self.imu if row[0] <= t]
        if (len(imu) < 4 or t-imu[-1][0] > .032 or abs(t-stamp(att)) > .032
                or att.orientation_covariance[0] < 0 or abs(t-stamp(sample)) > .04
                or not sample.min_range <= sample.range <= sample.max_range):
            self.reason = 'unpaired attitude, IMU or range'
            return
        dt = msg.integration_time_us*1.e-6
        if not .005 <= dt <= .15:
            raise ValueError('invalid flow integration time')
        flow = np.array([msg.integrated_x,msg.integrated_y])/dt
        gyro = np.array([msg.integrated_xgyro,msg.integrated_ygyro,msg.integrated_zgyro])/dt
        row = dict(stamp=t, attitude_wxyz=px4Attitude(att.orientation), imu_frd=imu,
                   armed=state.armed, offboard=state.mode=='OFFBOARD', flow_frd=flow,
                   gyro_frd=gyro, dt=dt, quality=msg.quality, distance=sample.range)
        if self.extended is not None and 0. <= t-stamp(self.extended) <= 1.5:
            row['landed'] = self.extended.landed_state == 1
        front = tag = tof = None
        if self.front is not None and self.front[0] <= t:
            front, self.front = self.front, None
        if self.tag is not None and self.tag[0] <= t:
            if t-self.tag[0] <= .04:
                tagStamp, tag = self.tag
            self.tag = None
        if self.tof is not None and self.tof.stamp <= t:
            tof, self.tof = self.tof, None
        if self.output is not None:
            if front is not None:
                self.output.seen['front'] = front[0]
            if tag is not None:
                self.output.seen['tag'] = tagStamp
            if tof is not None:
                self.output.seen['tof'] = tof.stamp
        self.reason = 'waiting for next flow'
        return self.stream.accept(row, front=front, tag=tag, tof=tof)

    def inertial(self, msg):
        if msg.header.frame_id != 'imu':
            return
        w,a = msg.angular_velocity,msg.linear_acceleration
        self.imu.append([stamp(msg), w.x,w.y,w.z,a.x,a.y,a.z])


def listen(stream, limit, rosArgs, *, fcuUrl=None, hardware=False, reliableImages=False):
    import rclpy
    from rclpy.qos import qos_profile_sensor_data as sensor
    from cv_bridge import CvBridge
    from sensor_msgs.msg import Imu, Range, Image
    from mavros_msgs.msg import ExtendedState, OpticalFlowRad, State

    bridge = CvBridge()
    rclpy.init(args=rosArgs)
    node = rclpy.create_node('waypoint_flight')
    backend = None
    try:
        if fcuUrl is not None:
            if limit is not None or node.get_parameter('use_sim_time').value:
                raise ValueError('output requires uninterrupted wall-clock input')
            backend = openOutput(node, fcuUrl, hardware)
        output = OutputGate(backend, stream.flat) if backend else None
        inputs = Measurements(stream, output)
        def now():
            return node.get_clock().now().nanoseconds*1.e-9

        def receive(msg):
            before = stream.count
            target = inputs.tick(msg, now())
            if output and before != stream.count and not stream.port.stopped:
                phase = output.send(stream.telemetry, target, now())
                if phase != getattr(inputs,'phase',None):
                    node.get_logger().info('waypoint output ' + phase)
                    inputs.phase = phase

        def front(msg):
            inputs.front = stamp(msg), bridge.imgmsg_to_cv2(msg, 'rgb8')

        def tag(msg):
            inputs.tag = stamp(msg), bridge.imgmsg_to_cv2(msg, 'mono8')

        def zones(msg):
            if msg.encoding != '16UC1':
                raise ValueError('expected slant millimetres in 16UC1')
            inputs.tof = TofFrame(stamp(msg), bridge.imgmsg_to_cv2(msg))

        node.create_subscription(State, '/mavros/state', lambda m: setattr(inputs,'state',m), sensor)
        node.create_subscription(ExtendedState, '/mavros/extended_state',
                                 lambda m: setattr(inputs, 'extended', m), sensor)
        node.create_subscription(Imu, '/mavros/imu/data', lambda m: inputs.attitudes.append(m), sensor)
        node.create_subscription(Imu, '/boom_birds/imu', inputs.inertial, sensor)
        node.create_subscription(Range, '/boom_birds/platform/range', lambda m: setattr(inputs,'distance',m), sensor)
        node.create_subscription(OpticalFlowRad, '/boom_birds/flow_frd', receive, sensor)
        imageQos = 1 if reliableImages else sensor
        node.create_subscription(Image, '/boom_birds/front_rect', front, imageQos)
        if not stream.flat:
            node.create_subscription(Image, '/boom_birds/down_rect', tag, imageQos)
            node.create_subscription(Image, '/boom_birds/tmf_slant_mm', zones, sensor)
        last, count = time.monotonic(), 0
        while rclpy.ok() and not stream.port.stopped and (limit is None or stream.count < limit):
            rclpy.spin_once(node, timeout_sec=.05)
            if count != stream.count:
                last, count = time.monotonic(), stream.count
            if time.monotonic()-last > (.15 if count else 10.):
                stream.port.fail('telemetry_stall' if count else 'startup_timeout')
                raise TimeoutError(inputs.reason)
    finally:
        if backend is not None:
            backend.close()
        node.destroy_node()
        rclpy.try_shutdown()
