"""ボルトスポーン・ケース生成・カメラ画角内配置ロジックの単体テスト."""

import math
from pathlib import Path
import xml.etree.ElementTree as ET

from bolt_picking_sim.bolt_spawner_utils import (
    ArucoMarkerSpec,
    BOLT_MATERIAL_SPECS,
    BOLT_SIZE_SPECS_MM,
    BoltCaseConfig,
    BoltSpawnConfig,
    CameraFovConfig,
    check_obb_2d_overlap,
    compute_camera_pose_and_axes,
    generate_aruco_marker_sdf,
    generate_bolt_case_sdf,
    generate_bolt_sdf,
    generate_random_bolts,
    is_aruco_marker_in_camera_fov,
    is_bolt_in_camera_fov,
    is_case_in_camera_fov,
    project_world_point_to_image_px,
    SpawnedBolt,
)
import cv2
import numpy as np
import pytest
import yaml


def test_bolt_case_fits_in_camera_fov_and_clears_robot_base() -> None:
    """デフォルトのボルトケースがロボットベースと干渉せずカメラ画角内に収まることを検証する."""
    case_cfg = BoltCaseConfig()
    camera_cfg = CameraFovConfig()

    # ロボットベース衝突ボックス (x <= 0.079 m) に対して十分なクリアランスがあること
    case_min_x_m = case_cfg.center_x_m - case_cfg.outer_length_x_m / 2.0
    assert case_min_x_m > 0.079 + 0.020

    # ボルトケースの全 8 頂点がカメラ画角内 (20px 以上のマージン) に収まること
    assert is_case_in_camera_fov(case_cfg, camera_cfg, margin_px=20.0) is True


def test_generate_random_bolts_constraints_across_seeds() -> None:
    """M6〜M10・長さ 10〜30mm のボルト 5 本がケース内かつ画角内に非重複で配置されることを検証する."""
    case_cfg = BoltCaseConfig()
    camera_cfg = CameraFovConfig()
    spawn_cfg = BoltSpawnConfig(
        count=5,
        sizes=('M6', 'M8', 'M10'),
        length_min_mm=10.0,
        length_max_mm=30.0,
    )

    inner_x_min_m = case_cfg.center_x_m - case_cfg.inner_length_x_m / 2.0
    inner_x_max_m = case_cfg.center_x_m + case_cfg.inner_length_x_m / 2.0
    inner_y_min_m = case_cfg.center_y_m - case_cfg.inner_width_y_m / 2.0
    inner_y_max_m = case_cfg.center_y_m + case_cfg.inner_width_y_m / 2.0

    observed_materials: set[str] = set()
    for seed in range(25):
        bolts = generate_random_bolts(case_cfg, camera_cfg, spawn_cfg, seed=seed)
        assert len(bolts) == 5

        obbs: list[tuple[float, float, float, float, float]] = []
        for bolt in bolts:
            assert bolt.size_name in {'M6', 'M8', 'M10'}
            assert bolt.material_name in {'stainless', 'cast_iron'}
            observed_materials.add(bolt.material_name)
            assert 10.0 <= bolt.length_mm <= 30.0
            assert 6.0 <= bolt.shaft_diameter_mm <= 10.0

            # ボルト載置高さがロボット底面付近（ケース底面直上）であること
            expected_z_m = (
                case_cfg.floor_z_m
                + bolt.head_width_across_flats_m / 2.0
                + spawn_cfg.drop_clearance_m
            )
            assert bolt.z_m == pytest.approx(expected_z_m, abs=1e-6)

            # 全 8 頂点がケース内壁の内側に収まること
            half_len_m = bolt.total_length_m / 2.0
            half_w_m = bolt.head_across_corners_m / 2.0
            ext_x_m = half_len_m * abs(math.cos(bolt.yaw_rad)) + half_w_m * abs(
                math.sin(bolt.yaw_rad)
            )
            ext_y_m = half_len_m * abs(math.sin(bolt.yaw_rad)) + half_w_m * abs(
                math.cos(bolt.yaw_rad)
            )
            assert bolt.x_m - ext_x_m >= inner_x_min_m
            assert bolt.x_m + ext_x_m <= inner_x_max_m
            assert bolt.y_m - ext_y_m >= inner_y_min_m
            assert bolt.y_m + ext_y_m <= inner_y_max_m

            # カメラ画角内（マージン込み）に収まること
            assert is_bolt_in_camera_fov(bolt, case_cfg.floor_z_m, camera_cfg) is True

            # 既配置ボルトと重ならないこと
            cand_obb = (bolt.x_m, bolt.y_m, half_len_m, half_w_m, bolt.yaw_rad)
            for prev_obb in obbs:
                assert check_obb_2d_overlap(cand_obb, prev_obb, clearance_m=0.0) is False
            obbs.append(cand_obb)

    # 複数試行の中でステンレス・鋳鉄の双方がランダムに出現すること
    assert observed_materials == {'stainless', 'cast_iron'}


def test_generate_random_bolts_supports_all_m6_to_m10_sizes_and_seed_reproducibility() -> None:
    """M6〜M10 の全サイズ指定およびシード再現性が正しく機能することを検証する."""
    case_cfg = BoltCaseConfig()
    camera_cfg = CameraFovConfig()
    spawn_cfg = BoltSpawnConfig(
        count=5,
        sizes=tuple(sorted(BOLT_SIZE_SPECS_MM.keys())),
        length_min_mm=10.0,
        length_max_mm=30.0,
    )

    first = generate_random_bolts(case_cfg, camera_cfg, spawn_cfg, seed=777)
    second = generate_random_bolts(case_cfg, camera_cfg, spawn_cfg, seed=777)
    assert first == second

    # 不正なサイズ・材質・本数は ValueError を送出すること
    with pytest.raises(ValueError):
        generate_random_bolts(
            case_cfg,
            camera_cfg,
            BoltSpawnConfig(count=5, sizes=('M12',)),
            seed=1,
        )
    with pytest.raises(ValueError):
        generate_random_bolts(
            case_cfg,
            camera_cfg,
            BoltSpawnConfig(count=5, materials=('brass',)),
            seed=1,
        )
    with pytest.raises(ValueError):
        generate_random_bolts(
            case_cfg,
            camera_cfg,
            BoltSpawnConfig(count=0),
            seed=1,
        )


def test_camera_projection_matches_gripper_tip_center() -> None:
    """基準姿勢 [0, 0, 0, 0] の D435 RGB カメラが 2 指ハンド先端をオフセット分右寄りかつ上下中央へ投影することを検証する."""
    camera_cfg = CameraFovConfig(robot_angles_deg=(0.0, 0.0, 0.0, 0.0))
    # 初期姿勢の 2 指ハンド先端ワールド座標: (0.147 + 0.060, 0.0, 0.131305 + 0.135 - 0.105)
    gripper_tip_m = (0.207, 0.0, 0.161305)
    u_px, v_px, zc_m = project_world_point_to_image_px(gripper_tip_m, camera_cfg)
    assert zc_m > 0.05
    focal_px = (camera_cfg.width_px / 2.0) / math.tan(camera_cfg.horizontal_fov_rad / 2.0)
    expected_u_px = camera_cfg.width_px / 2.0 + focal_px * (
        camera_cfg.color_offset_y_m / zc_m
    )
    assert abs(u_px - expected_u_px) < 5.0
    assert camera_cfg.width_px / 2.0 < u_px < camera_cfg.width_px
    assert abs(v_px - camera_cfg.height_px / 2.0) < 15.0

    # ベース旋回角 joint_1 = +90 deg のとき、+Y 側の RGB オフセットがワールド -X 側へ回転すること
    rotated_cfg = CameraFovConfig(robot_angles_deg=(90.0, 0.0, 0.0, 0.0))
    cam_pos_m, _, _, _ = compute_camera_pose_and_axes(rotated_cfg)
    assert cam_pos_m[0] == pytest.approx(-camera_cfg.color_offset_y_m, abs=1e-6)


def test_generated_case_and_bolt_sdf_are_well_formed() -> None:
    """生成されるボルトケース SDF および六角ボルト SDF が有効な Gazebo SDF であることを検証する."""
    case_cfg = BoltCaseConfig()
    case_sdf = generate_bolt_case_sdf(case_cfg)
    case_root = ET.fromstring(case_sdf)
    assert case_root.tag == 'sdf'
    case_model = case_root.find('model')
    assert case_model is not None
    assert case_model.attrib.get('name') == case_cfg.model_name
    static_elem = case_model.find('static')
    assert static_elem is not None and static_elem.text == 'true'

    case_link = case_model.find('link')
    assert case_link is not None
    collision_names = {c.attrib['name'] for c in case_link.findall('collision')}
    assert {
        'bottom_plate_collision',
        'wall_front_collision',
        'wall_back_collision',
        'wall_left_collision',
        'wall_right_collision',
    } == collision_names

    bolts = generate_random_bolts(seed=42)
    bolt = bolts[0]
    bolt_sdf = generate_bolt_sdf(bolt)
    bolt_root = ET.fromstring(bolt_sdf)
    assert bolt_root.tag == 'sdf'
    bolt_model = bolt_root.find('model')
    assert bolt_model is not None
    assert bolt_model.attrib.get('name') == bolt.name
    bolt_static = bolt_model.find('static')
    assert bolt_static is not None and bolt_static.text == 'false'

    bolt_link = bolt_model.find('link')
    assert bolt_link is not None
    mass_elem = bolt_link.find('./inertial/mass')
    assert mass_elem is not None and float(mass_elem.text or '0') > 0.0

    for inertia_tag in ('ixx', 'iyy', 'izz'):
        elem = bolt_link.find(f'./inertial/inertia/{inertia_tag}')
        assert elem is not None and float(elem.text or '0') > 0.0

    bolt_col_names = {c.attrib['name'] for c in bolt_link.findall('collision')}
    assert {
        'hex_head_0_collision',
        'hex_head_1_collision',
        'hex_head_2_collision',
        'shaft_collision',
    } == bolt_col_names

    # 頭部・軸部の全コリジョンに把持安定用のねじり摩擦設定が含まれること
    for col_elem in bolt_link.findall('collision'):
        torsional_coeff = float(
            col_elem.findtext('./surface/friction/torsional/coefficient') or '0'
        )
        patch_radius = float(
            col_elem.findtext('./surface/friction/torsional/patch_radius') or '0'
        )
        assert torsional_coeff > 0.0
        assert patch_radius > 0.0


def test_stainless_and_cast_iron_bolt_sdf_materials() -> None:
    """ステンレスと鋳鉄のボルトで色・PBR 金属反射・密度が正しく差別化されることを検証する."""
    common_kwargs = {
        'size_name': 'M8',
        'shaft_diameter_mm': 8.0,
        'length_mm': 20.0,
        'head_width_across_flats_mm': 13.0,
        'head_height_mm': 5.3,
        'x_m': 0.17,
        'y_m': 0.0,
        'z_m': 0.01,
        'yaw_rad': 0.0,
    }
    stainless_bolt = SpawnedBolt(
        name='bolt_stainless',
        material_name='stainless',
        **common_kwargs,
    )
    cast_iron_bolt = SpawnedBolt(
        name='bolt_cast_iron',
        material_name='cast_iron',
        **common_kwargs,
    )

    stainless_root = ET.fromstring(generate_bolt_sdf(stainless_bolt))
    cast_iron_root = ET.fromstring(generate_bolt_sdf(cast_iron_bolt))

    ss_mat = stainless_root.find("./model/link/visual[@name='shaft_visual']/material")
    ci_mat = cast_iron_root.find("./model/link/visual[@name='shaft_visual']/material")
    assert ss_mat is not None and ci_mat is not None

    ss_diffuse = [float(v) for v in (ss_mat.findtext('diffuse') or '').split()]
    ci_diffuse = [float(v) for v in (ci_mat.findtext('diffuse') or '').split()]
    assert ss_diffuse[0] > ci_diffuse[0] + 0.4

    ss_metal = float(ss_mat.findtext('./pbr/metal/metalness') or '0')
    ci_metal = float(ci_mat.findtext('./pbr/metal/metalness') or '0')
    ss_rough = float(ss_mat.findtext('./pbr/metal/roughness') or '1')
    ci_rough = float(ci_mat.findtext('./pbr/metal/roughness') or '0')
    assert ss_metal > ci_metal
    assert ss_rough < ci_rough

    # 密度差（stainless: 7930 > cast_iron: 7200 kg/m^3）により質量が異なること
    ss_mass = float(stainless_root.findtext('./model/link/inertial/mass') or '0')
    ci_mass = float(cast_iron_root.findtext('./model/link/inertial/mass') or '0')
    assert ss_mass > ci_mass > 0.0
    expected_ratio = (
        BOLT_MATERIAL_SPECS['stainless'].density_kg_m3
        / BOLT_MATERIAL_SPECS['cast_iron'].density_kg_m3
    )
    assert (ss_mass / ci_mass) == pytest.approx(expected_ratio, abs=1e-3)


def test_default_aruco_markers_fit_in_fov_and_are_detectable_from_sdf() -> None:
    """YAML 定義の 3 個の ArUco マーカが画角内・ケース外に収まり SDF が正しく検出可能であることを検証する."""
    spawner_yaml = Path(__file__).resolve().parent.parent / 'config' / 'bolt_spawner.yaml'
    with spawner_yaml.open('r', encoding='utf-8') as f:
        data = yaml.safe_load(f)

    params = data['bolt_spawner']['ros__parameters']
    aruco_cfg = params['aruco_markers']
    ids = list(aruco_cfg['ids'])
    xs = list(aruco_cfg['x_positions_m'])
    ys = list(aruco_cfg['y_positions_m'])
    assert len(ids) == 3

    case_cfg = BoltCaseConfig()
    camera_cfg = CameraFovConfig()
    case_x_min = case_cfg.center_x_m - case_cfg.outer_length_x_m / 2.0
    case_x_max = case_cfg.center_x_m + case_cfg.outer_length_x_m / 2.0
    case_y_min = case_cfg.center_y_m - case_cfg.outer_width_y_m / 2.0
    case_y_max = case_cfg.center_y_m + case_cfg.outer_width_y_m / 2.0

    aruco_dict = cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_4X4_50)
    detector = cv2.aruco.ArucoDetector(aruco_dict, cv2.aruco.DetectorParameters())

    for marker_id, x_m, y_m in zip(ids, xs, ys):
        spec = ArucoMarkerSpec(
            model_name=f'aruco_marker_{marker_id}',
            marker_id=int(marker_id),
            x_m=float(x_m),
            y_m=float(y_m),
            dict_name=str(aruco_cfg['dictionary']),
            marker_size_m=float(aruco_cfg['marker_size_m']),
            quiet_zone_m=float(aruco_cfg['quiet_zone_m']),
            plate_thickness_m=float(aruco_cfg['plate_thickness_m']),
        )
        half_p = spec.plate_size_m / 2.0

        # ケース外に配置されていること（XY 投影が非重複）
        overlaps_case = not (
            (spec.x_m + half_p <= case_x_min)
            or (spec.x_m - half_p >= case_x_max)
            or (spec.y_m + half_p <= case_y_min)
            or (spec.y_m - half_p >= case_y_max)
        )
        assert overlaps_case is False

        # カメラ初期画角内に収まること
        assert is_aruco_marker_in_camera_fov(spec, camera_cfg, margin_px=20.0) is True

        # SDF の黒セル配置を上面 (+Z) から画像化して OpenCV ArUcoDetector で正しく読めること
        sdf_xml = generate_aruco_marker_sdf(spec)
        root = ET.fromstring(sdf_xml)
        img_size = 240
        scale_px_per_m = img_size / (spec.plate_size_m * 1.4)
        canvas = np.full((img_size, img_size), 245, dtype=np.uint8)
        for vis in root.findall('./model/link/visual'):
            if not vis.attrib.get('name', '').startswith('cell_'):
                continue
            pose_vals = [float(v) for v in (vis.findtext('pose') or '').split()]
            size_vals = [float(v) for v in (vis.findtext('./geometry/box/size') or '').split()]
            cx_px = img_size / 2.0 + pose_vals[0] * scale_px_per_m
            cy_px = img_size / 2.0 - pose_vals[1] * scale_px_per_m
            hw_px = size_vals[0] * scale_px_per_m / 2.0
            hh_px = size_vals[1] * scale_px_per_m / 2.0
            cv2.rectangle(
                canvas,
                (int(round(cx_px - hw_px)), int(round(cy_px - hh_px))),
                (int(round(cx_px + hw_px)), int(round(cy_px + hh_px))),
                0,
                -1,
            )
        _, det_ids, _ = detector.detectMarkers(canvas)
        assert det_ids is not None
        assert int(det_ids[0][0]) == int(marker_id)
