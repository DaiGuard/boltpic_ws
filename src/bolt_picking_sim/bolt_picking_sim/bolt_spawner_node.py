"""Gazebo シミュレーション上にボルトケースとランダムなボルトをスポーンする ROS 2 ノード."""

import json
import math
import subprocess
import threading
import time

from bolt_picking_sim.bolt_spawner_utils import (
    ArucoMarkerSpec,
    BoltCaseConfig,
    BoltSpawnConfig,
    CameraFovConfig,
    generate_aruco_marker_sdf,
    generate_bolt_case_sdf,
    generate_bolt_sdf,
    generate_random_bolts,
    is_aruco_marker_in_camera_fov,
    is_case_in_camera_fov,
    SpawnedBolt,
)
from bolt_picking_sim.sim_rviz_marker_utils import build_sim_scene_marker_array
import rclpy
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from rosgraph_msgs.msg import Clock
from std_msgs.msg import String
from std_srvs.srv import Trigger
from visualization_msgs.msg import MarkerArray


class BoltSpawnerNode(Node):
    """ボルトケースおよびカメラ画角内のランダムボルトを Gazebo にスポーンするノード."""

    def __init__(self) -> None:
        """パラメータ読み込み・通信インターフェース初期化を行う."""
        super().__init__('bolt_spawner')
        self._declare_parameters()

        self._world_name = str(self.get_parameter('world_name').value)
        self._spawn_case_enabled = bool(self.get_parameter('spawn_case').value)
        self._spawn_aruco_markers_enabled = bool(
            self.get_parameter('spawn_aruco_markers').value
        )
        self._wait_for_sim_timeout_s = float(self.get_parameter('wait_for_sim_timeout_s').value)
        self._spawn_cmd_timeout_s = float(self.get_parameter('spawn_cmd_timeout_s').value)
        self._spawn_retry_count = int(self.get_parameter('spawn_retry_count').value)
        self._spawn_retry_interval_s = float(self.get_parameter('spawn_retry_interval_s').value)
        self._keep_alive = bool(self.get_parameter('keep_alive').value)
        self._publish_rviz_markers = bool(self.get_parameter('publish_rviz_markers').value)
        self._rviz_markers_topic = str(self.get_parameter('rviz_markers_topic').value)
        self._rviz_frame_id = str(self.get_parameter('rviz_frame_id').value)
        seed_param = int(self.get_parameter('random_seed').value)
        self._initial_seed: int | None = None if seed_param < 0 else seed_param

        self._case_cfg = BoltCaseConfig(
            model_name=str(self.get_parameter('case.model_name').value),
            center_x_m=float(self.get_parameter('case.center_x_m').value),
            center_y_m=float(self.get_parameter('case.center_y_m').value),
            base_z_m=float(self.get_parameter('case.base_z_m').value),
            inner_length_x_m=float(self.get_parameter('case.inner_length_x_m').value),
            inner_width_y_m=float(self.get_parameter('case.inner_width_y_m').value),
            wall_thickness_m=float(self.get_parameter('case.wall_thickness_m').value),
            wall_height_m=float(self.get_parameter('case.wall_height_m').value),
            bottom_thickness_m=float(self.get_parameter('case.bottom_thickness_m').value),
        )

        angles_param = list(self.get_parameter('camera.robot_initial_angles_deg').value)
        if len(angles_param) != 4:
            self.get_logger().warn(
                'camera.robot_initial_angles_deg の要素数が 4 ではないため [0, 0, 0, 0] を使用します'
            )
            angles_tuple = (0.0, 0.0, 0.0, 0.0)
        else:
            angles_tuple = (
                float(angles_param[0]),
                float(angles_param[1]),
                float(angles_param[2]),
                float(angles_param[3]),
            )

        self._camera_cfg = CameraFovConfig(
            robot_base_height_m=float(self.get_parameter('camera.robot_base_height_m').value),
            rear_arm_length_m=float(self.get_parameter('camera.rear_arm_length_m').value),
            forearm_length_m=float(self.get_parameter('camera.forearm_length_m').value),
            mount_x_m=float(self.get_parameter('camera.mount_x_m').value),
            mount_y_m=float(self.get_parameter('camera.mount_y_m').value),
            mount_z_m=float(self.get_parameter('camera.mount_z_m').value),
            color_offset_x_m=float(self.get_parameter('camera.color_offset_x_m').value),
            color_offset_y_m=float(self.get_parameter('camera.color_offset_y_m').value),
            color_offset_z_m=float(self.get_parameter('camera.color_offset_z_m').value),
            pitch_rad=float(self.get_parameter('camera.pitch_rad').value),
            width_px=int(self.get_parameter('camera.width_px').value),
            height_px=int(self.get_parameter('camera.height_px').value),
            horizontal_fov_rad=float(self.get_parameter('camera.horizontal_fov_rad').value),
            near_clip_m=float(self.get_parameter('camera.near_clip_m').value),
            fov_margin_px=float(self.get_parameter('camera.fov_margin_px').value),
            robot_angles_deg=angles_tuple,
        )

        raw_sizes = list(self.get_parameter('bolt.sizes').value)
        raw_materials = list(self.get_parameter('bolt.materials').value)
        self._spawn_cfg = BoltSpawnConfig(
            count=int(self.get_parameter('bolt.count').value),
            sizes=tuple(str(s) for s in raw_sizes),
            materials=tuple(str(m) for m in raw_materials),
            length_min_mm=float(self.get_parameter('bolt.length_min_mm').value),
            length_max_mm=float(self.get_parameter('bolt.length_max_mm').value),
            length_step_mm=float(self.get_parameter('bolt.length_step_mm').value),
            wall_clearance_m=float(self.get_parameter('bolt.wall_clearance_m').value),
            bolt_clearance_m=float(self.get_parameter('bolt.bolt_clearance_m').value),
            drop_clearance_m=float(self.get_parameter('bolt.drop_clearance_m').value),
            steel_density_kg_m3=float(self.get_parameter('bolt.steel_density_kg_m3').value),
            max_attempts_per_bolt=int(self.get_parameter('bolt.max_attempts_per_bolt').value),
            max_layout_retries=int(self.get_parameter('bolt.max_layout_retries').value),
        )

        self._aruco_markers = self._load_aruco_marker_specs()
        self._clock_received_event = threading.Event()
        self._spawn_lock = threading.Lock()
        self._spawned_bolt_names: list[str] = []
        self._case_spawned = False
        self._aruco_markers_spawned = False

        self._clock_sub = self.create_subscription(
            Clock,
            '/clock',
            self._on_clock,
            10,
        )

        latched_qos = QoSProfile(
            depth=1,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
            reliability=ReliabilityPolicy.RELIABLE,
        )
        self._spawned_bolts_pub = self.create_publisher(
            String,
            '/bolt_spawner/spawned_bolts',
            latched_qos,
        )
        self._rviz_markers_pub = self.create_publisher(
            MarkerArray,
            self._rviz_markers_topic,
            latched_qos,
        )
        self._respawn_srv = self.create_service(
            Trigger,
            '/respawn_bolts',
            self._respawn_bolts_callback,
        )

    def _declare_parameters(self) -> None:
        """ROS パラメータのデフォルト値を宣言する."""
        self.declare_parameter('world_name', 'bolt_picking_world')
        self.declare_parameter('spawn_case', True)
        self.declare_parameter('spawn_aruco_markers', True)
        self.declare_parameter('random_seed', -1)
        self.declare_parameter('wait_for_sim_timeout_s', 20.0)
        self.declare_parameter('spawn_cmd_timeout_s', 15.0)
        self.declare_parameter('spawn_retry_count', 5)
        self.declare_parameter('spawn_retry_interval_s', 1.0)
        self.declare_parameter('keep_alive', True)
        self.declare_parameter('publish_rviz_markers', True)
        self.declare_parameter('rviz_markers_topic', '/bolt_spawner/markers')
        self.declare_parameter('rviz_frame_id', 'magician_root_link')

        # ケース設定
        self.declare_parameter('case.model_name', 'bolt_case')
        self.declare_parameter('case.center_x_m', 0.230)
        self.declare_parameter('case.center_y_m', 0.0325)
        self.declare_parameter('case.base_z_m', 0.0)
        self.declare_parameter('case.inner_length_x_m', 0.090)
        self.declare_parameter('case.inner_width_y_m', 0.140)
        self.declare_parameter('case.wall_thickness_m', 0.005)
        self.declare_parameter('case.wall_height_m', 0.018)
        self.declare_parameter('case.bottom_thickness_m', 0.002)

        # カメラ画角計算設定（dobot_magician_camera.urdf.xacro と整合）
        self.declare_parameter('camera.robot_base_height_m', 0.131305)
        self.declare_parameter('camera.rear_arm_length_m', 0.135)
        self.declare_parameter('camera.forearm_length_m', 0.147)
        self.declare_parameter('camera.mount_x_m', 0.108)
        self.declare_parameter('camera.mount_y_m', 0.0)
        self.declare_parameter('camera.mount_z_m', -0.015)
        self.declare_parameter('camera.color_offset_x_m', 0.0)
        self.declare_parameter('camera.color_offset_y_m', 0.0325)
        self.declare_parameter('camera.color_offset_z_m', 0.0042)
        self.declare_parameter('camera.pitch_rad', 0.490)
        self.declare_parameter('camera.width_px', 640)
        self.declare_parameter('camera.height_px', 480)
        self.declare_parameter('camera.horizontal_fov_rad', 1.0471975512)
        self.declare_parameter('camera.near_clip_m', 0.02)
        self.declare_parameter('camera.fov_margin_px', 20.0)
        self.declare_parameter('camera.robot_initial_angles_deg', [0.0, 25.0, -5.0, 0.0])

        # ボルト設定
        self.declare_parameter('bolt.count', 5)
        self.declare_parameter('bolt.sizes', ['M6', 'M8', 'M10'])
        self.declare_parameter('bolt.materials', ['stainless', 'cast_iron'])
        self.declare_parameter('bolt.length_min_mm', 10.0)
        self.declare_parameter('bolt.length_max_mm', 30.0)
        self.declare_parameter('bolt.length_step_mm', 1.0)
        self.declare_parameter('bolt.wall_clearance_m', 0.004)
        self.declare_parameter('bolt.bolt_clearance_m', 0.006)
        self.declare_parameter('bolt.drop_clearance_m', 0.001)
        self.declare_parameter('bolt.steel_density_kg_m3', 0.0)
        self.declare_parameter('bolt.max_attempts_per_bolt', 120)
        self.declare_parameter('bolt.max_layout_retries', 20)

        # 箱外側へ別体配置する 3 個の ArUco マーカ設定
        self.declare_parameter('aruco_markers.dictionary', 'DICT_4X4_50')
        self.declare_parameter('aruco_markers.marker_size_m', 0.025)
        self.declare_parameter('aruco_markers.quiet_zone_m', 0.003)
        self.declare_parameter('aruco_markers.plate_thickness_m', 0.001)
        self.declare_parameter('aruco_markers.ids', [0, 1, 2])
        self.declare_parameter('aruco_markers.x_positions_m', [0.250, 0.240, 0.155])
        self.declare_parameter('aruco_markers.y_positions_m', [0.135, -0.072, 0.135])
        self.declare_parameter('aruco_markers.z_positions_m', [0.0, 0.0, 0.0])
        self.declare_parameter('aruco_markers.yaw_positions_rad', [0.0, 0.0, 0.0])

    def _load_aruco_marker_specs(self) -> list[ArucoMarkerSpec]:
        """ROS パラメータからスポーン対象の ArUco マーカ仕様リストを構築する."""
        dict_name = str(self.get_parameter('aruco_markers.dictionary').value)
        marker_size_m = float(self.get_parameter('aruco_markers.marker_size_m').value)
        quiet_zone_m = float(self.get_parameter('aruco_markers.quiet_zone_m').value)
        plate_thickness_m = float(self.get_parameter('aruco_markers.plate_thickness_m').value)

        ids = [int(v) for v in list(self.get_parameter('aruco_markers.ids').value)]
        xs = [float(v) for v in list(self.get_parameter('aruco_markers.x_positions_m').value)]
        ys = [float(v) for v in list(self.get_parameter('aruco_markers.y_positions_m').value)]
        zs = [float(v) for v in list(self.get_parameter('aruco_markers.z_positions_m').value)]
        yaws = [
            float(v) for v in list(self.get_parameter('aruco_markers.yaw_positions_rad').value)
        ]

        count = min(len(ids), len(xs), len(ys))
        if not (len(ids) == len(xs) == len(ys)):
            self.get_logger().warn(
                'aruco_markers の ids / x_positions_m / y_positions_m の長さが一致しないため '
                f'先頭 {count} 件のみ使用します'
            )

        specs: list[ArucoMarkerSpec] = []
        for idx in range(count):
            marker_id = ids[idx]
            z_m = zs[idx] if idx < len(zs) else 0.0
            yaw_rad = yaws[idx] if idx < len(yaws) else 0.0
            specs.append(
                ArucoMarkerSpec(
                    model_name=f'aruco_marker_{marker_id}',
                    marker_id=marker_id,
                    x_m=xs[idx],
                    y_m=ys[idx],
                    z_m=z_m,
                    yaw_rad=yaw_rad,
                    dict_name=dict_name,
                    marker_size_m=marker_size_m,
                    quiet_zone_m=quiet_zone_m,
                    plate_thickness_m=plate_thickness_m,
                )
            )
        return specs

    def _on_clock(self, msg: Clock) -> None:
        """Gazebo の /clock 受信を記録する."""
        del msg
        self._clock_received_event.set()

    def _wait_for_simulation_ready(self) -> bool:
        """Gazebo シミュレーションの起動完了（/clock 配信開始）を待機する."""
        if self._clock_received_event.is_set():
            return True
        self.get_logger().info('Gazebo シミュレーションの起動完了（/clock）を待機しています...')
        deadline = time.monotonic() + self._wait_for_sim_timeout_s
        while rclpy.ok() and time.monotonic() < deadline:
            rclpy.spin_once(self, timeout_sec=0.1)
            if self._clock_received_event.is_set():
                return True
        self.get_logger().warn(
            f'{self._wait_for_sim_timeout_s:.1f} 秒以内に /clock を受信できませんでした。'
            'そのままスポーンを試行します。'
        )
        return False

    def _spawn_sdf_entity(
        self,
        entity_name: str,
        sdf_xml: str,
        x_m: float,
        y_m: float,
        z_m: float,
        yaw_rad: float = 0.0,
    ) -> bool:
        """SDF XML 文字列を直接渡して ros_gz_sim create でモデルをスポーンする."""
        cmd = [
            'ros2',
            'run',
            'ros_gz_sim',
            'create',
            '-world',
            self._world_name,
            '-name',
            entity_name,
            '-string',
            sdf_xml,
            '-x',
            f'{x_m:.6f}',
            '-y',
            f'{y_m:.6f}',
            '-z',
            f'{z_m:.6f}',
            '-Y',
            f'{yaw_rad:.6f}',
        ]
        for attempt in range(1, max(1, self._spawn_retry_count) + 1):
            try:
                result = subprocess.run(
                    cmd,
                    check=False,
                    capture_output=True,
                    text=True,
                    timeout=self._spawn_cmd_timeout_s,
                )
            except subprocess.TimeoutExpired:
                self.get_logger().error(
                    f'{entity_name} のスポーンがタイムアウトしました '
                    f'(試行 {attempt}/{self._spawn_retry_count})'
                )
            else:
                if result.returncode == 0:
                    return True
                err_msg = (result.stderr or result.stdout).strip()
                self.get_logger().warn(
                    f'{entity_name} のスポーンに失敗しました '
                    f'(試行 {attempt}/{self._spawn_retry_count}): {err_msg}'
                )
            if attempt < self._spawn_retry_count:
                time.sleep(self._spawn_retry_interval_s)
        return False

    def _remove_gz_entity(self, entity_name: str) -> bool:
        """Gazebo ワールドから指定名のモデルを削除する."""
        cmd = [
            'gz',
            'service',
            '-s',
            f'/world/{self._world_name}/remove',
            '--reqtype',
            'gz.msgs.Entity',
            '--reptype',
            'gz.msgs.Boolean',
            '--timeout',
            str(int(self._spawn_cmd_timeout_s * 1000)),
            '--req',
            f'name: "{entity_name}" type: MODEL',
        ]
        try:
            result = subprocess.run(
                cmd,
                check=False,
                capture_output=True,
                text=True,
                timeout=self._spawn_cmd_timeout_s,
            )
            return result.returncode == 0
        except (FileNotFoundError, subprocess.TimeoutExpired) as exc:
            self.get_logger().warn(f'{entity_name} の削除に失敗しました: {exc}')
            return False

    def _publish_spawned_bolts(self, bolts: list[SpawnedBolt]) -> None:
        """スポーンしたボルトのメタデータを JSON 文字列で配信する."""
        payload = {
            'case': {
                'model_name': self._case_cfg.model_name,
                'center_x_m': self._case_cfg.center_x_m,
                'center_y_m': self._case_cfg.center_y_m,
                'floor_z_m': self._case_cfg.floor_z_m,
            },
            'aruco_markers': [marker.to_dict() for marker in self._aruco_markers],
            'bolts': [bolt.to_dict() for bolt in bolts],
        }
        msg = String()
        msg.data = json.dumps(payload, ensure_ascii=False)
        self._spawned_bolts_pub.publish(msg)
        self._publish_scene_markers(bolts)

    def _publish_scene_markers(self, bolts: list[SpawnedBolt]) -> None:
        """RViz2 比較用にスポーン初期真値（ケース・ArUco・ボルト）の MarkerArray を配信する."""
        if not self._publish_rviz_markers:
            return
        marker_array = build_sim_scene_marker_array(
            stamp_msg=self.get_clock().now().to_msg(),
            frame_id=self._rviz_frame_id,
            case_cfg=self._case_cfg,
            aruco_markers=self._aruco_markers,
            bolts=bolts,
            include_case=self._spawn_case_enabled,
            include_aruco_markers=self._spawn_aruco_markers_enabled,
        )
        self._rviz_markers_pub.publish(marker_array)

    def spawn_initial_scene(self) -> bool:
        """起動時にボルトケースとランダムボルト 5 本を Gazebo へスポーンする."""
        self._wait_for_simulation_ready()

        with self._spawn_lock:
            if self._spawn_case_enabled and not self._case_spawned:
                if not is_case_in_camera_fov(self._case_cfg, self._camera_cfg):
                    self.get_logger().warn(
                        'ボルトケースの一部がカメラ画角外になる可能性があります。'
                        '配置パラメータを確認してください。'
                    )
                case_sdf = generate_bolt_case_sdf(self._case_cfg)
                ok = self._spawn_sdf_entity(
                    entity_name=self._case_cfg.model_name,
                    sdf_xml=case_sdf,
                    x_m=self._case_cfg.center_x_m,
                    y_m=self._case_cfg.center_y_m,
                    z_m=self._case_cfg.base_z_m,
                    yaw_rad=0.0,
                )
                if not ok:
                    self.get_logger().error('ボルトケースのスポーンに失敗したため停止します')
                    return False
                self._case_spawned = True
                self.get_logger().info(
                    f'ボルトケース ({self._case_cfg.model_name}) を '
                    f'({self._case_cfg.center_x_m:.3f}, {self._case_cfg.center_y_m:.3f}, '
                    f'{self._case_cfg.base_z_m:.3f}) m にスポーンしました'
                )

            if self._spawn_aruco_markers_enabled and not self._aruco_markers_spawned:
                for marker in self._aruco_markers:
                    if not is_aruco_marker_in_camera_fov(marker, self._camera_cfg):
                        self.get_logger().warn(
                            f'ArUco マーカ ({marker.model_name}, ID={marker.marker_id}) が'
                            '初期カメラ画角外になる可能性があります。配置パラメータを確認してください。'
                        )
                    marker_sdf = generate_aruco_marker_sdf(marker)
                    ok = self._spawn_sdf_entity(
                        entity_name=marker.model_name,
                        sdf_xml=marker_sdf,
                        x_m=marker.x_m,
                        y_m=marker.y_m,
                        z_m=marker.z_m,
                        yaw_rad=marker.yaw_rad,
                    )
                    if not ok:
                        self.get_logger().error(
                            f'ArUco マーカ ({marker.model_name}) のスポーンに失敗したため停止します'
                        )
                        return False
                    self.get_logger().info(
                        f'ArUco マーカ ({marker.model_name}, ID={marker.marker_id}) を '
                        f'({marker.x_m:.3f}, {marker.y_m:.3f}, {marker.z_m:.3f}) m にスポーンしました'
                    )
                self._aruco_markers_spawned = True

            return self._spawn_random_bolts_locked(seed=self._initial_seed)

    def _spawn_random_bolts_locked(self, seed: int | None = None) -> bool:
        """ランダムなボルト群を生成して Gazebo へスポーンする（呼び出し側でロック取得済み）."""
        try:
            bolts = generate_random_bolts(
                case_cfg=self._case_cfg,
                camera_cfg=self._camera_cfg,
                spawn_cfg=self._spawn_cfg,
                seed=seed,
            )
        except (ValueError, RuntimeError) as exc:
            self.get_logger().error(f'ボルト配置の生成に失敗しました: {exc}')
            return False

        spawned_names: list[str] = []
        for bolt in bolts:
            density_override = (
                self._spawn_cfg.steel_density_kg_m3
                if self._spawn_cfg.steel_density_kg_m3 > 0.0
                else None
            )
            bolt_sdf = generate_bolt_sdf(
                bolt,
                steel_density_kg_m3=density_override,
            )
            ok = self._spawn_sdf_entity(
                entity_name=bolt.name,
                sdf_xml=bolt_sdf,
                x_m=bolt.x_m,
                y_m=bolt.y_m,
                z_m=bolt.z_m,
                yaw_rad=bolt.yaw_rad,
            )
            if not ok:
                self.get_logger().error(f'{bolt.name} のスポーンに失敗しました')
                return False
            spawned_names.append(bolt.name)
            self.get_logger().info(
                f'ボルトをスポーンしました: {bolt.name} '
                f'({bolt.size_name} x {bolt.length_mm:.1f}mm, '
                f'material={bolt.material_name}, '
                f'pos=({bolt.x_m:.3f}, {bolt.y_m:.3f}, {bolt.z_m:.3f})m, '
                f'yaw={math.degrees(bolt.yaw_rad):.1f}deg)'
            )

        self._spawned_bolt_names = spawned_names
        self._publish_spawned_bolts(bolts)
        self.get_logger().info(
            f'合計 {len(bolts)} 本のボルトをケース内（カメラ画角内）へスポーン完了しました'
        )
        return True

    def _respawn_bolts_callback(
        self,
        request: Trigger.Request,
        response: Trigger.Response,
    ) -> Trigger.Response:
        """既存ボルトを削除し、新たにランダムなボルト群を再スポーンするサービス."""
        del request
        with self._spawn_lock:
            for name in self._spawned_bolt_names:
                self._remove_gz_entity(name)
            self._spawned_bolt_names = []
            # 削除が Gazebo 側に反映されるまで少し待つ
            time.sleep(0.2)

            ok = self._spawn_random_bolts_locked(seed=None)
            response.success = ok
            response.message = (
                f'{len(self._spawned_bolt_names)} 本のボルトを再スポーンしました'
                if ok
                else 'ボルトの再スポーンに失敗しました'
            )
            return response

    @property
    def keep_alive(self) -> bool:
        """スポーン後にサービス待機のためノードを維持するかどうかを返す."""
        return self._keep_alive


def main(args: list[str] | None = None) -> None:
    """ノードのエントリポイント."""
    rclpy.init(args=args)
    node = BoltSpawnerNode()
    try:
        node.spawn_initial_scene()
        if node.keep_alive:
            rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
