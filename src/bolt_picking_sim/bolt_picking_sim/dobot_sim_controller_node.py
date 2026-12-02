"""Gazebo 上の Dobot を magician_ros2 互換インターフェースで制御するアダプタノード."""

import math
import time

from bolt_picking_sim.dobot_kinematics_utils import (
    compute_forward_kinematics_mm,
    compute_inverse_kinematics_deg,
    dobot_angles_deg_to_urdf_rad,
    DobotGeometryMm,
    interpolate_cartesian_trajectory_deg,
    interpolate_joint_trajectory_deg,
    is_within_joint_limits_deg,
    JointLimitsDeg,
    urdf_rad_to_dobot_angles_deg,
)
from dobot_msgs.action import PointToPoint
from dobot_msgs.msg import GripperStatus
from dobot_msgs.srv import GripperControl
from geometry_msgs.msg import PoseStamped, TransformStamped
import rclpy
from rclpy.action import ActionServer, CancelResponse, GoalResponse
from rclpy.action.server import ServerGoalHandle
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from sensor_msgs.msg import JointState
from std_msgs.msg import Float64
from tf2_ros import TransformBroadcaster


ARM_JOINTS = (
    'magician_joint_1',
    'magician_joint_2',
    'magician_joint_3',
    'magician_joint_mimic_1',
    'magician_joint_mimic_2',
    'magician_joint_4',
)
GRIPPER_JOINTS = (
    'magician_joint_prismatic_l',
    'magician_joint_prismatic_r',
)
VALID_MOTION_TYPES = {
    PointToPoint.Goal.MOTION_TYPE_MOVJ_XYZ,
    PointToPoint.Goal.MOTION_TYPE_MOVL_XYZ,
    PointToPoint.Goal.MOTION_TYPE_MOVJ_ANGLE,
    PointToPoint.Goal.MOTION_TYPE_MOVL_ANGLE,
}


class DobotSimControllerNode(Node):
    """Gazebo 上の Dobot Magician を magician_ros2 互換 API で制御するノード."""

    def __init__(self) -> None:
        """パラメータ読み込みと ROS 2 通信インターフェースを初期化する."""
        super().__init__('dobot_sim_controller')
        self._callback_group = ReentrantCallbackGroup()

        self._declare_parameters()
        self._geometry = DobotGeometryMm(
            rear_arm_length_mm=float(self.get_parameter('kinematics.rear_arm_length_mm').value),
            forearm_length_mm=float(self.get_parameter('kinematics.forearm_length_mm').value),
        )
        self._limits = JointLimitsDeg(
            axis_1_min_deg=float(self.get_parameter('limits.axis_1_min_deg').value),
            axis_1_max_deg=float(self.get_parameter('limits.axis_1_max_deg').value),
            axis_2_min_deg=float(self.get_parameter('limits.axis_2_min_deg').value),
            axis_2_max_deg=float(self.get_parameter('limits.axis_2_max_deg').value),
            axis_3_min_deg=float(self.get_parameter('limits.axis_3_min_deg').value),
            axis_3_max_deg=float(self.get_parameter('limits.axis_3_max_deg').value),
            axis_4_min_deg=float(self.get_parameter('limits.axis_4_min_deg').value),
            axis_4_max_deg=float(self.get_parameter('limits.axis_4_max_deg').value),
        )
        self._max_joint_speed_deg_s = float(
            self.get_parameter('motion.max_joint_speed_deg_s').value
        )
        self._max_linear_speed_mm_s = float(
            self.get_parameter('motion.max_linear_speed_mm_s').value
        )
        self._control_rate_hz = float(self.get_parameter('motion.control_rate_hz').value)
        self._position_tolerance_mm = float(
            self.get_parameter('motion.position_tolerance_mm').value
        )
        self._angle_tolerance_deg = float(
            self.get_parameter('motion.angle_tolerance_deg').value
        )
        self._action_timeout_s = float(self.get_parameter('motion.action_timeout_s').value)
        self._gripper_open_m = float(self.get_parameter('gripper.open_position_m').value)
        self._gripper_close_m = float(self.get_parameter('gripper.close_position_m').value)
        self._gripper_wait_s = float(self.get_parameter('gripper.actuation_wait_s').value)
        cmd_prefix = str(self.get_parameter('command_topic_prefix').value)

        # 現在の関節状態 [rad]
        self._joint_positions_rad: dict[str, float] = {
            name: 0.0 for name in ARM_JOINTS + GRIPPER_JOINTS
        }
        self._has_joint_state = False

        # Gazebo 関節目標位置パブリッシャ
        self._cmd_pubs = {
            name: self.create_publisher(Float64, f'{cmd_prefix}/{name}', 10)
            for name in ARM_JOINTS + GRIPPER_JOINTS
        }

        # magician_ros2 互換の状態パブリッシャ
        self._dobot_joint_pub = self.create_publisher(JointState, 'dobot_joint_states', 10)
        self._tcp_pub = self.create_publisher(PoseStamped, 'dobot_TCP', 10)
        self._gripper_status_pub = self.create_publisher(GripperStatus, 'gripper_status_rviz', 10)
        self._tf_broadcaster = TransformBroadcaster(self)

        self._joint_state_sub = self.create_subscription(
            JointState,
            '/joint_states',
            self._on_joint_states,
            10,
            callback_group=self._callback_group,
        )

        # magician_ros2 互換 Action / Service サーバー
        self._ptp_action_server = ActionServer(
            self,
            PointToPoint,
            'PTP_action',
            execute_callback=self._execute_ptp_callback,
            goal_callback=self._goal_ptp_callback,
            cancel_callback=self._cancel_ptp_callback,
            callback_group=self._callback_group,
        )
        self._gripper_service = self.create_service(
            GripperControl,
            'dobot_gripper_service',
            self._gripper_service_callback,
            callback_group=self._callback_group,
        )

        state_pub_period_s = 1.0 / float(self.get_parameter('state_publish_rate_hz').value)
        self._state_timer = self.create_timer(
            state_pub_period_s,
            self._publish_robot_state,
            callback_group=self._callback_group,
        )
        self.get_logger().info(
            'Dobot Gazebo 互換制御アダプタを起動しました (/PTP_action, /dobot_gripper_service)'
        )

    def _declare_parameters(self) -> None:
        """ROS パラメータのデフォルト値を宣言する."""
        self.declare_parameter('command_topic_prefix', '/dobot_magician/cmd_pos')
        self.declare_parameter('state_publish_rate_hz', 20.0)
        self.declare_parameter('kinematics.rear_arm_length_mm', 135.0)
        self.declare_parameter('kinematics.forearm_length_mm', 147.0)
        self.declare_parameter('limits.axis_1_min_deg', -125.0)
        self.declare_parameter('limits.axis_1_max_deg', 125.0)
        self.declare_parameter('limits.axis_2_min_deg', -5.0)
        self.declare_parameter('limits.axis_2_max_deg', 90.0)
        self.declare_parameter('limits.axis_3_min_deg', -15.0)
        self.declare_parameter('limits.axis_3_max_deg', 70.0)
        self.declare_parameter('limits.axis_4_min_deg', -150.0)
        self.declare_parameter('limits.axis_4_max_deg', 150.0)
        self.declare_parameter('motion.max_joint_speed_deg_s', 90.0)
        self.declare_parameter('motion.max_linear_speed_mm_s', 150.0)
        self.declare_parameter('motion.control_rate_hz', 25.0)
        self.declare_parameter('motion.position_tolerance_mm', 2.0)
        self.declare_parameter('motion.angle_tolerance_deg', 1.5)
        self.declare_parameter('motion.action_timeout_s', 15.0)
        self.declare_parameter('gripper.open_position_m', 0.0135)
        self.declare_parameter('gripper.close_position_m', 0.0)
        self.declare_parameter('gripper.actuation_wait_s', 0.4)

    def _on_joint_states(self, msg: JointState) -> None:
        """Gazebo からブリッジされた /joint_states を内部状態へ反映する."""
        for name, position_rad in zip(msg.name, msg.position):
            if name in self._joint_positions_rad:
                self._joint_positions_rad[name] = float(position_rad)
        self._has_joint_state = True

    def _get_current_dobot_angles_deg(self) -> list[float]:
        """現在の Dobot 規約関節角 [deg] を返す."""
        return urdf_rad_to_dobot_angles_deg(
            self._joint_positions_rad['magician_joint_1'],
            self._joint_positions_rad['magician_joint_2'],
            self._joint_positions_rad['magician_joint_3'],
            self._joint_positions_rad['magician_joint_4'],
        )

    def _get_current_tcp_pose_mm(self) -> list[float]:
        """現在の手先位置・姿勢 [x_mm, y_mm, z_mm, r_deg] を返す."""
        angles_deg = self._get_current_dobot_angles_deg()
        return compute_forward_kinematics_mm(
            angles_deg[0], angles_deg[1], angles_deg[2], angles_deg[3], self._geometry
        )

    def _send_arm_command_deg(self, angles_deg: list[float]) -> None:
        """Dobot 規約関節角 [deg] を Gazebo の各関節コマンドトピックへ送信する."""
        urdf_targets_rad = dobot_angles_deg_to_urdf_rad(angles_deg)
        for joint_name, target_rad in urdf_targets_rad.items():
            msg = Float64()
            msg.data = float(target_rad)
            self._cmd_pubs[joint_name].publish(msg)

    def _publish_robot_state(self) -> None:
        """Gazebo 互換の /dobot_joint_states, /dobot_TCP, TCP TF を配信する."""
        now_msg = self.get_clock().now().to_msg()
        angles_deg = self._get_current_dobot_angles_deg()
        tcp_mm = compute_forward_kinematics_mm(
            angles_deg[0], angles_deg[1], angles_deg[2], angles_deg[3], self._geometry
        )

        # /dobot_joint_states (Dobot 規約角 [rad])
        js_msg = JointState()
        js_msg.header.stamp = now_msg
        js_msg.name = [
            'magician_joint_1',
            'magician_joint_2',
            'magician_joint_3',
            'magician_joint_4',
            'magician_joint_prismatic_l',
        ]
        js_msg.position = [
            math.radians(angles_deg[0]),
            math.radians(angles_deg[1]),
            math.radians(angles_deg[2]),
            math.radians(angles_deg[3]),
            self._joint_positions_rad['magician_joint_prismatic_l'],
        ]
        self._dobot_joint_pub.publish(js_msg)

        # /dobot_TCP (magician_base_link 基準 [m])
        yaw_rad = math.radians(tcp_mm[3])
        qz = math.sin(yaw_rad / 2.0)
        qw = math.cos(yaw_rad / 2.0)

        tcp_msg = PoseStamped()
        tcp_msg.header.stamp = now_msg
        tcp_msg.header.frame_id = 'magician_base_link'
        tcp_msg.pose.position.x = tcp_mm[0] / 1000.0
        tcp_msg.pose.position.y = tcp_mm[1] / 1000.0
        tcp_msg.pose.position.z = tcp_mm[2] / 1000.0
        tcp_msg.pose.orientation.z = qz
        tcp_msg.pose.orientation.w = qw
        self._tcp_pub.publish(tcp_msg)

        tf_msg = TransformStamped()
        tf_msg.header.stamp = now_msg
        tf_msg.header.frame_id = 'magician_base_link'
        tf_msg.child_frame_id = 'TCP'
        tf_msg.transform.translation.x = tcp_msg.pose.position.x
        tf_msg.transform.translation.y = tcp_msg.pose.position.y
        tf_msg.transform.translation.z = tcp_msg.pose.position.z
        tf_msg.transform.rotation.z = qz
        tf_msg.transform.rotation.w = qw
        self._tf_broadcaster.sendTransform(tf_msg)

    def _validate_ptp_goal(self, goal: PointToPoint.Goal) -> tuple[bool, str]:
        """PTP アクションゴールの妥当性と可動範囲を検証する."""
        if goal.motion_type not in VALID_MOTION_TYPES:
            return False, f'未対応の motion_type です: {goal.motion_type}'

        if not (0.0 < goal.velocity_ratio <= 1.0 and 0.0 < goal.acceleration_ratio <= 1.0):
            return False, 'velocity_ratio / acceleration_ratio は (0.0, 1.0] の範囲で指定してください'

        target = [float(v) for v in goal.target_pose]
        if goal.motion_type in (
            PointToPoint.Goal.MOTION_TYPE_MOVJ_XYZ,
            PointToPoint.Goal.MOTION_TYPE_MOVL_XYZ,
        ):
            angles_deg = compute_inverse_kinematics_deg(
                target[0], target[1], target[2], target[3], self._geometry
            )
            if angles_deg is None:
                return False, f'目標位置 {target} は逆運動学解が存在しません（可動範囲外）'
            if not is_within_joint_limits_deg(angles_deg, self._limits):
                return False, f'目標位置 {target} の関節角 {angles_deg} が可動範囲外です'
            return True, 'OK'

        if not is_within_joint_limits_deg(target, self._limits):
            return False, f'目標関節角 {target} が可動範囲外です'
        return True, 'OK'

    def _goal_ptp_callback(self, goal_request: PointToPoint.Goal) -> GoalResponse:
        """PTP アクションの受信時に目標の安全性をチェックする."""
        is_valid, reason = self._validate_ptp_goal(goal_request)
        if not is_valid:
            self.get_logger().error(f'PTP ゴールを拒否しました: {reason}')
            return GoalResponse.REJECT
        self.get_logger().info(
            f'PTP ゴールを受理しました: mode={goal_request.motion_type}, '
            f'target={[round(float(v), 2) for v in goal_request.target_pose]}'
        )
        return GoalResponse.ACCEPT

    def _cancel_ptp_callback(self, goal_handle: ServerGoalHandle) -> CancelResponse:
        """PTP アクションのキャンセル要求を受理する."""
        del goal_handle
        self.get_logger().info('PTP ゴールのキャンセル要求を受理しました')
        return CancelResponse.ACCEPT

    def _build_waypoints_deg(
        self,
        motion_type: int,
        target: list[float],
        velocity_ratio: float,
    ) -> list[list[float]] | None:
        """動作モードに応じた関節角ウェイポイント列 [deg] を生成する."""
        start_angles_deg = self._get_current_dobot_angles_deg()
        start_pose_mm = self._get_current_tcp_pose_mm()

        is_cartesian = motion_type in (
            PointToPoint.Goal.MOTION_TYPE_MOVJ_XYZ,
            PointToPoint.Goal.MOTION_TYPE_MOVL_XYZ,
        )
        is_linear = motion_type in (
            PointToPoint.Goal.MOTION_TYPE_MOVL_XYZ,
            PointToPoint.Goal.MOTION_TYPE_MOVL_ANGLE,
        )

        if is_cartesian:
            target_angles_deg = compute_inverse_kinematics_deg(
                target[0], target[1], target[2], target[3], self._geometry
            )
            if target_angles_deg is None:
                return None
            target_pose_mm = target
        else:
            target_angles_deg = target
            target_pose_mm = compute_forward_kinematics_mm(
                target[0], target[1], target[2], target[3], self._geometry
            )

        if is_linear:
            dist_mm = math.sqrt(sum((target_pose_mm[i] - start_pose_mm[i]) ** 2 for i in range(3)))
            speed_mm_s = max(1.0, self._max_linear_speed_mm_s * velocity_ratio)
            duration_s = max(0.2, dist_mm / speed_mm_s)
            num_steps = max(1, int(math.ceil(duration_s * self._control_rate_hz)))
            return interpolate_cartesian_trajectory_deg(
                start_pose_mm, target_pose_mm, num_steps, self._geometry, self._limits
            )

        max_delta_deg = max(
            abs(target_angles_deg[i] - start_angles_deg[i]) for i in range(4)
        )
        speed_deg_s = max(1.0, self._max_joint_speed_deg_s * velocity_ratio)
        duration_s = max(0.2, max_delta_deg / speed_deg_s)
        num_steps = max(1, int(math.ceil(duration_s * self._control_rate_hz)))
        return interpolate_joint_trajectory_deg(start_angles_deg, target_angles_deg, num_steps)

    def _get_feedback_pose(self, motion_type: int) -> list[float]:
        """動作モードに応じた現在姿勢（XYZ [mm] または関節角 [deg]）を返す."""
        if motion_type in (
            PointToPoint.Goal.MOTION_TYPE_MOVJ_XYZ,
            PointToPoint.Goal.MOTION_TYPE_MOVL_XYZ,
        ):
            return self._get_current_tcp_pose_mm()
        return self._get_current_dobot_angles_deg()

    def _is_target_reached(
        self,
        motion_type: int,
        target: list[float],
        current: list[float],
    ) -> bool:
        """目標姿勢への到達判定を行う."""
        if motion_type in (
            PointToPoint.Goal.MOTION_TYPE_MOVJ_XYZ,
            PointToPoint.Goal.MOTION_TYPE_MOVL_XYZ,
        ):
            pos_ok = all(
                abs(target[i] - current[i]) <= self._position_tolerance_mm for i in range(3)
            )
            rot_ok = abs(target[3] - current[3]) <= self._angle_tolerance_deg
            return pos_ok and rot_ok
        return all(abs(target[i] - current[i]) <= self._angle_tolerance_deg for i in range(4))

    def _execute_ptp_callback(self, goal_handle: ServerGoalHandle) -> PointToPoint.Result:
        """PTP アクションを実行し、Gazebo 上のロボットを目標姿勢へ移動させる."""
        request = goal_handle.request
        target = [float(v) for v in request.target_pose]
        motion_type = int(request.motion_type)
        velocity_ratio = float(request.velocity_ratio)

        waypoints_deg = self._build_waypoints_deg(motion_type, target, velocity_ratio)
        result = PointToPoint.Result()
        if waypoints_deg is None:
            self.get_logger().error('直線補間経路上に可動範囲外の点があるため安全停止します')
            goal_handle.abort()
            result.achieved_pose = self._get_feedback_pose(motion_type)
            return result

        dt_s = 1.0 / self._control_rate_hz
        start_time_s = time.monotonic()
        feedback_msg = PointToPoint.Feedback()

        # 補間ウェイポイントを順次送信
        for wp_deg in waypoints_deg:
            if goal_handle.is_cancel_requested:
                self._send_arm_command_deg(self._get_current_dobot_angles_deg())
                goal_handle.canceled()
                result.achieved_pose = self._get_feedback_pose(motion_type)
                return result

            if time.monotonic() - start_time_s > self._action_timeout_s:
                self.get_logger().error('PTP 動作がタイムアウトしました。現在位置で停止します')
                self._send_arm_command_deg(self._get_current_dobot_angles_deg())
                goal_handle.abort()
                result.achieved_pose = self._get_feedback_pose(motion_type)
                return result

            self._send_arm_command_deg(wp_deg)
            feedback_msg.current_pose = self._get_feedback_pose(motion_type)
            goal_handle.publish_feedback(feedback_msg)
            time.sleep(dt_s)

        # 最終目標への整定待ち
        final_angles_deg = waypoints_deg[-1]
        while True:
            if goal_handle.is_cancel_requested:
                self._send_arm_command_deg(self._get_current_dobot_angles_deg())
                goal_handle.canceled()
                result.achieved_pose = self._get_feedback_pose(motion_type)
                return result

            self._send_arm_command_deg(final_angles_deg)
            current_pose = self._get_feedback_pose(motion_type)
            feedback_msg.current_pose = current_pose
            goal_handle.publish_feedback(feedback_msg)

            if self._is_target_reached(motion_type, target, current_pose):
                goal_handle.succeed()
                result.achieved_pose = current_pose
                self.get_logger().info(
                    f'PTP 動作が完了しました: achieved={[round(v, 2) for v in current_pose]}'
                )
                return result

            if time.monotonic() - start_time_s > self._action_timeout_s:
                self.get_logger().error('PTP 整定待ちがタイムアウトしました。安全停止します')
                self._send_arm_command_deg(self._get_current_dobot_angles_deg())
                goal_handle.abort()
                result.achieved_pose = current_pose
                return result

            time.sleep(dt_s)

    def _gripper_service_callback(
        self,
        request: GripperControl.Request,
        response: GripperControl.Response,
    ) -> GripperControl.Response:
        """グリッパ開閉サービス要求を Gazebo の左右爪関節へ反映する."""
        state = request.gripper_state.strip().lower()
        status_msg = GripperStatus()
        status_msg.header.stamp = self.get_clock().now().to_msg()

        if state == 'open':
            left_target_m = self._gripper_open_m
            status_msg.status = 'opened'
        elif state == 'close':
            left_target_m = self._gripper_close_m
            status_msg.status = 'closed'
        else:
            self.get_logger().error(f'不正な gripper_state 要求です: {request.gripper_state}')
            response.success = False
            response.message = 'Invalid service request (expected "open" or "close")'
            return response

        left_msg = Float64()
        left_msg.data = float(left_target_m)
        right_msg = Float64()
        right_msg.data = float(-left_target_m)

        self._cmd_pubs['magician_joint_prismatic_l'].publish(left_msg)
        self._cmd_pubs['magician_joint_prismatic_r'].publish(right_msg)
        time.sleep(self._gripper_wait_s)

        self._gripper_status_pub.publish(status_msg)
        response.success = True
        response.message = f'Gripper state changed to {status_msg.status}'
        self.get_logger().info(f'グリッパを {status_msg.status} に制御しました')
        return response


def main(args: list[str] | None = None) -> None:
    """ノードのエントリポイント."""
    rclpy.init(args=args)
    node = DobotSimControllerNode()
    executor = MultiThreadedExecutor()
    executor.add_node(node)
    try:
        executor.spin()
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
