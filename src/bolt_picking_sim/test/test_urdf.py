"""オンハンドカメラ付き Dobot Magician URDF の検証テスト."""

import math
from pathlib import Path
import subprocess
import xml.etree.ElementTree as ET


PACKAGE_ROOT = Path(__file__).resolve().parent.parent
XACRO_PATH = PACKAGE_ROOT / 'urdf' / 'dobot_magician_camera.urdf.xacro'
WORLD_PATH = PACKAGE_ROOT / 'worlds' / 'bolt_picking.sdf'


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

    # オンハンドカメラセンサー定義が存在することを確認
    sensors = root.findall(".//gazebo[@reference='camera_link']/sensor[@type='camera']")
    assert len(sensors) == 1
    assert sensors[0].attrib.get('name') == 'onhand_camera'
    topic_elem = sensors[0].find('topic')
    assert topic_elem is not None and topic_elem.text == '/camera/image_raw'


def test_camera_aims_at_gripper_tip() -> None:
    """カメラ筐体とセンサーが連動し、光軸が2指ハンド先端付近を向いていることを検証する."""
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

    # 2指ハンド先端側 (-X) へ正のピッチ角で傾いていることを確認
    assert cam_pitch_rad > 0.0

    # camera_link の +X 光軸は magician_link_4 基準で (-sin(pitch), 0, -cos(pitch))
    gripper_tip_x_m = 0.060
    gripper_tip_y_m = 0.0
    gripper_tip_z_m = -0.105
    ray_dir_x = -math.sin(cam_pitch_rad)
    ray_dir_z = -math.cos(cam_pitch_rad)

    # 光軸が Z = gripper_tip_z_m 平面と交差する点が2指ハンド先端の 5mm 以内であること
    distance_m = (gripper_tip_z_m - cam_z_m) / ray_dir_z
    assert distance_m > 0.0
    hit_x_m = cam_x_m + distance_m * ray_dir_x
    assert abs(hit_x_m - gripper_tip_x_m) < 0.005
    assert abs(cam_y_m - gripper_tip_y_m) < 0.005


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
