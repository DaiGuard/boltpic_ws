"""オンハンドカメラ付き Dobot Magician URDF の検証テスト."""

import math
from pathlib import Path
import subprocess
import xml.etree.ElementTree as ET


PACKAGE_ROOT = Path(__file__).resolve().parent.parent
XACRO_PATH = PACKAGE_ROOT / 'urdf' / 'dobot_magician_camera.urdf.xacro'
WORLD_PATH = PACKAGE_ROOT / 'worlds' / 'bolt_picking.sdf'
GUI_CONFIG_PATH = PACKAGE_ROOT / 'config' / 'gz_sim_gui.config'


def _expand_xacro() -> ET.Element:
    """Xacro を展開して URDF のルート要素を返す."""
    result = subprocess.run(
        ['xacro', str(XACRO_PATH)],
        check=True,
        capture_output=True,
        text=True,
    )
    return ET.fromstring(result.stdout)


def test_xacro_expands_valid_urdf() -> None:
    """Xacro がエラーなく展開でき、必須リンク・ジョイント・カメラセンサーを含むことを検証する."""
    root = _expand_xacro()
    assert root.tag == 'robot'
    assert root.attrib.get('name') == 'dobot_magician'

    link_names = {link.attrib['name'] for link in root.findall('link')}
    expected_links = {
        'world',
        'magician_root_link',
        'magician_base_link',
        'magician_link_1',
        'magician_link_2',
        'magician_link_3',
        'magician_link_4',
        'magician_link_gripper_core',
        'magician_link_gripper_jaw_left',
        'magician_link_gripper_jaw_right',
        'camera_bracket_link',
        'camera_mount_link',
        'camera_link',
        'camera_optical_frame',
    }
    assert expected_links.issubset(link_names)

    # カメラブラケットリンクが自作 STL メッシュを参照していることを確認
    bracket_link = root.find("./link[@name='camera_bracket_link']")
    assert bracket_link is not None
    bracket_mesh = bracket_link.find('./visual/geometry/mesh')
    assert bracket_mesh is not None
    assert bracket_mesh.attrib.get('filename') == (
        'package://bolt_picking_sim/meshes/realsense_bracket.stl'
    )
    assert bracket_mesh.attrib.get('scale') == '0.001 0.001 0.001'
    assert (PACKAGE_ROOT / 'meshes' / 'realsense_bracket.stl').is_file()

    # カメラ筐体リンクが法線・マテリアル付き RealSense 単体メッシュを参照していることを確認
    camera_link = root.find("./link[@name='camera_mount_link']")
    assert camera_link is not None
    camera_mesh = camera_link.find('./visual/geometry/mesh')
    assert camera_mesh is not None
    assert camera_mesh.attrib.get('filename') == (
        'package://bolt_picking_sim/meshes/realsense_d435i.dae'
    )
    assert (PACKAGE_ROOT / 'meshes' / 'realsense_d435i.dae').is_file()

    # 物理リンクすべてに正の質量が設定されていることを確認
    static_dummy_links = {'world', 'magician_root_link', 'camera_optical_frame'}
    for link in root.findall('link'):
        name = link.attrib['name']
        if name in static_dummy_links:
            continue
        mass_elem = link.find('./inertial/mass')
        assert mass_elem is not None, f'{name} に inertial/mass が未定義'
        assert float(mass_elem.attrib['value']) > 0.0, f'{name} の質量が 0 以下'

    # 全可動ジョイントのリミットが lower <= upper を満たすことを確認
    for joint in root.findall('joint'):
        if joint.attrib.get('type') in {'revolute', 'prismatic'}:
            limit_elem = joint.find('limit')
            assert limit_elem is not None, f'{joint.attrib["name"]} に limit が未定義'
            lower = float(limit_elem.attrib['lower'])
            upper = float(limit_elem.attrib['upper'])
            assert lower <= upper, f'{joint.attrib["name"]} の limit が不正: {lower} > {upper}'

    # オンハンドカメラセンサー定義が存在することを確認（RealSense D435 とトピック名を統一）
    sensors = root.findall(".//gazebo[@reference='camera_link']/sensor[@type='camera']")
    assert len(sensors) == 1
    assert sensors[0].attrib.get('name') == 'onhand_camera'
    topic_elem = sensors[0].find('topic')
    assert topic_elem is not None and topic_elem.text == '/camera/color/image_raw'
    info_topic_elem = sensors[0].find('./camera/camera_info_topic')
    assert info_topic_elem is not None and info_topic_elem.text == '/camera/color/camera_info'


def test_camera_aims_at_gripper_tip() -> None:
    """カメラ筐体と D435 RGB センサー位置が連動し、光軸が2指ハンド先端方向を向くことを検証する."""
    root = _expand_xacro()
    joints = {joint.attrib['name']: joint for joint in root.findall('joint')}

    mount_joint = joints['camera_mount_joint']
    sensor_joint = joints['camera_joint']

    assert mount_joint.find('parent').attrib['link'] == 'magician_link_4'
    assert mount_joint.find('child').attrib['link'] == 'camera_mount_link'
    assert sensor_joint.find('parent').attrib['link'] == 'camera_mount_link'
    assert sensor_joint.find('child').attrib['link'] == 'camera_link'

    mount_origin = mount_joint.find('origin')
    assert mount_origin is not None
    cam_x_m, cam_y_m, cam_z_m = (float(v) for v in mount_origin.attrib['xyz'].split())
    _, cam_pitch_rad, _ = (float(v) for v in mount_origin.attrib['rpy'].split())

    # RealSense D435 の RGB センサー位置（筐体中心から Y=+32.5mm, 前面ガラス奥 Z=+4.2mm）
    sensor_origin = sensor_joint.find('origin')
    assert sensor_origin is not None
    off_x_m, off_y_m, off_z_m = (float(v) for v in sensor_origin.attrib['xyz'].split())
    assert abs(off_x_m - 0.0) < 1e-6
    assert abs(off_y_m - 0.0325) < 1e-6
    assert abs(off_z_m - 0.0042) < 1e-6

    # 2指ハンド先端側 (-X) へ正のピッチ角で傾いていることを確認
    assert cam_pitch_rad > 0.0

    # magician_link_4 基準の RGB カメラ光学原点と光軸方向 (-sin(pitch), 0, -cos(pitch))
    cp = math.cos(cam_pitch_rad)
    sp = math.sin(cam_pitch_rad)
    rgb_x_m = cam_x_m + off_x_m * cp + off_z_m * sp
    rgb_y_m = cam_y_m + off_y_m
    rgb_z_m = cam_z_m - off_x_m * sp + off_z_m * cp
    ray_dir_x = -sp
    ray_dir_z = -cp

    # 光軸が Z = gripper_tip_z_m 平面と交差する点が2指ハンド先端 X の 5mm 以内、
    # かつ Y が D435 RGB オフセット (+32.5mm) と一致すること
    gripper_tip_x_m = 0.060
    gripper_tip_y_m = 0.0
    gripper_tip_z_m = -0.105
    distance_m = (gripper_tip_z_m - rgb_z_m) / ray_dir_z
    assert distance_m > 0.0
    hit_x_m = rgb_x_m + distance_m * ray_dir_x
    assert abs(hit_x_m - gripper_tip_x_m) < 0.005
    assert abs(rgb_y_m - (gripper_tip_y_m + 0.0325)) < 1e-6


def test_gripper_jaw_collisions_and_physics_support_bolt_grasping() -> None:
    """2指グリッパ爪のコリジョン先端位置・閉時ギャップ・摩擦・PID がボルト把持可能であることを検証する."""
    root = _expand_xacro()

    def _tip_bounds_m(
        joint_name: str,
        tip_link_name: str,
    ) -> tuple[float, float, float, float]:
        joint = root.find(f"./joint[@name='{joint_name}']")
        link = root.find(f"./link[@name='{tip_link_name}']")
        assert joint is not None and link is not None
        j_origin = joint.find('origin')
        c_origin = link.find('./collision/origin')
        box = link.find('./collision/geometry/box')
        assert j_origin is not None and c_origin is not None and box is not None
        _, jy_m, jz_m = (float(v) for v in j_origin.attrib['xyz'].split())
        _, cy_m, cz_m = (float(v) for v in c_origin.attrib['xyz'].split())
        _, sy_m, sz_m = (float(v) for v in box.attrib['size'].split())
        y_center_m = jy_m + cy_m
        z_center_m = jz_m + cz_m
        return (
            y_center_m - sy_m / 2.0,
            y_center_m + sy_m / 2.0,
            z_center_m - sz_m / 2.0,
            z_center_m + sz_m / 2.0,
        )

    left_y_min_m, _, left_z_min_m, _ = _tip_bounds_m(
        'magician_joint_gripper_jaw_left_tip',
        'magician_link_gripper_jaw_left_tip',
    )
    _, right_y_max_m, right_z_min_m, _ = _tip_bounds_m(
        'magician_joint_gripper_jaw_right_tip',
        'magician_link_gripper_jaw_right_tip',
    )

    # 先端コリジョン下端がツールオフセット (-0.105m) に一致していること
    assert abs(left_z_min_m - (-0.105)) < 1e-6
    assert abs(right_z_min_m - (-0.105)) < 1e-6

    # 完全閉 (q=0) で自己干渉せず、最小 M6 軸径 (6mm) 未満のギャップで挟み込めること
    closed_gap_m = left_y_min_m - right_y_max_m
    assert 0.0 < closed_gap_m < 0.006

    # 左右爪および先端パッドに高摩擦・ねじり摩擦の Gazebo 表面設定が付与されていること
    for link_name in (
        'magician_link_gripper_jaw_left',
        'magician_link_gripper_jaw_left_tip',
        'magician_link_gripper_jaw_right',
        'magician_link_gripper_jaw_right_tip',
    ):
        gz_elem = root.find(f"./gazebo[@reference='{link_name}']")
        assert gz_elem is not None
        assert float(gz_elem.findtext('mu1') or '0') >= 1.0
        assert float(gz_elem.findtext('mu2') or '0') >= 1.0
        torsional_coeff = float(
            gz_elem.findtext('./collision/surface/friction/torsional/coefficient') or '0'
        )
        assert torsional_coeff >= 1.0

    # グリッパ PID コントローラにボルト質量を支える十分な P ゲインが設定されていること
    for joint_name in ('magician_joint_prismatic_l', 'magician_joint_prismatic_r'):
        matched = [
            plugin
            for plugin in root.findall('.//gazebo/plugin')
            if plugin.findtext('joint_name') == joint_name
        ]
        assert len(matched) == 1
        assert float(matched[0].findtext('p_gain') or '0') >= 500.0


def test_world_sdf_is_well_formed() -> None:
    """ワールド SDF ファイルが有効な XML であり、カメラ用 Sensors システムを含むことを検証する."""
    tree = ET.parse(WORLD_PATH)
    root = tree.getroot()
    assert root.tag == 'sdf'

    world = root.find('world')
    assert world is not None
    assert world.attrib.get('name') == 'bolt_picking_world'

    plugin_names = {p.attrib.get('name') for p in world.findall('plugin')}
    assert 'gz::sim::systems::Physics' in plugin_names
    assert 'gz::sim::systems::Sensors' in plugin_names
    assert 'gz::sim::systems::SceneBroadcaster' in plugin_names


def test_gui_config_initial_camera_faces_robot_front() -> None:
    """Gazebo GUI 設定の初期カメラ視点がロボット斜め前方からロボット側を向くことを検証する."""
    raw_xml = GUI_CONFIG_PATH.read_text(encoding='utf-8')
    # Gazebo gui.config はルート要素を持たない XML フラグメント形式のためラップして検証する
    body = raw_xml.split('?>', maxsplit=1)[-1]
    root = ET.fromstring(f'<gui_config>{body}</gui_config>')

    scene_plugin = root.find("./plugin[@filename='MinimalScene']")
    assert scene_plugin is not None
    camera_pose_elem = scene_plugin.find('camera_pose')
    assert camera_pose_elem is not None and camera_pose_elem.text is not None

    x_m, y_m, z_m, roll_rad, pitch_rad, yaw_rad = (
        float(v) for v in camera_pose_elem.text.split()
    )

    # ロボット正面 (+X) 側の斜め上方かつ視認しやすい近距離に配置されていること
    assert x_m > 0.0
    assert abs(y_m) > 0.0
    assert z_m > 0.0
    assert math.hypot(x_m, y_m, z_m) < 2.0

    # 地面に対して水平 (roll = 0) かつ下向き (pitch > 0) でロボット原点方向 (-X) を向くこと
    assert abs(roll_rad) < 1e-6
    assert 0.0 < pitch_rad < math.pi / 2.0
    look_x = math.cos(yaw_rad) * math.cos(pitch_rad)
    look_y = math.sin(yaw_rad) * math.cos(pitch_rad)
    look_z = -math.sin(pitch_rad)
    assert look_x < 0.0
    assert look_z < 0.0

    # カメラ視線がロボット・ボルトケース中央付近 (0.09, 0.0, 0.12) をほぼ通ること
    target_x_m, target_y_m, target_z_m = 0.09, 0.0, 0.12
    dx_m = target_x_m - x_m
    dy_m = target_y_m - y_m
    dz_m = target_z_m - z_m
    distance_m = math.sqrt(dx_m * dx_m + dy_m * dy_m + dz_m * dz_m)
    dot = (dx_m * look_x + dy_m * look_y + dz_m * look_z) / distance_m
    assert dot > 0.999
