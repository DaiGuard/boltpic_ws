"""Gazebo 上にボルトおよびボルトケースをスポーンするための計算・SDF 生成ロジック（ROS 非依存）."""

from dataclasses import dataclass
import math
import random
import xml.etree.ElementTree as ET

import cv2


@dataclass(frozen=True)
class BoltSizeSpecMm:
    """ISO 4017 / JIS B 1180 準拠の六角ボルト規格寸法 [mm]."""

    size_name: str
    shaft_diameter_mm: float
    head_width_across_flats_mm: float
    head_height_mm: float

    @property
    def head_across_corners_mm(self) -> float:
        """六角頭部の対角距離 [mm] を返す."""
        return 2.0 * self.head_width_across_flats_mm / math.sqrt(3.0)


BOLT_SIZE_SPECS_MM: dict[str, BoltSizeSpecMm] = {
    'M6': BoltSizeSpecMm(
        size_name='M6',
        shaft_diameter_mm=6.0,
        head_width_across_flats_mm=10.0,
        head_height_mm=4.0,
    ),
    'M7': BoltSizeSpecMm(
        size_name='M7',
        shaft_diameter_mm=7.0,
        head_width_across_flats_mm=11.0,
        head_height_mm=4.8,
    ),
    'M8': BoltSizeSpecMm(
        size_name='M8',
        shaft_diameter_mm=8.0,
        head_width_across_flats_mm=13.0,
        head_height_mm=5.3,
    ),
    'M9': BoltSizeSpecMm(
        size_name='M9',
        shaft_diameter_mm=9.0,
        head_width_across_flats_mm=14.0,
        head_height_mm=5.8,
    ),
    'M10': BoltSizeSpecMm(
        size_name='M10',
        shaft_diameter_mm=10.0,
        head_width_across_flats_mm=16.0,
        head_height_mm=6.4,
    ),
}


@dataclass(frozen=True)
class BoltMaterialSpec:
    """ボルト材質（外観・PBR 反射・密度）の定義."""

    material_name: str
    ambient_rgba: tuple[float, float, float, float]
    diffuse_rgba: tuple[float, float, float, float]
    specular_rgba: tuple[float, float, float, float]
    metalness: float
    roughness: float
    density_kg_m3: float


BOLT_MATERIAL_SPECS: dict[str, BoltMaterialSpec] = {
    # ステンレス鋼（SUS304 相当：明るい銀白色・Ogre2 環境マップ無しでも金属光沢と明るさを保つ PBR 設定）
    'stainless': BoltMaterialSpec(
        material_name='stainless',
        ambient_rgba=(0.88, 0.90, 0.94, 1.0),
        diffuse_rgba=(0.92, 0.94, 0.97, 1.0),
        specular_rgba=(0.98, 0.99, 1.00, 1.0),
        metalness=0.25,
        roughness=0.24,
        density_kg_m3=7930.0,
    ),
    # 鋳鉄（黒皮・暗灰色・マットな粗面）
    'cast_iron': BoltMaterialSpec(
        material_name='cast_iron',
        ambient_rgba=(0.10, 0.10, 0.11, 1.0),
        diffuse_rgba=(0.13, 0.13, 0.15, 1.0),
        specular_rgba=(0.18, 0.18, 0.20, 1.0),
        metalness=0.08,
        roughness=0.85,
        density_kg_m3=7200.0,
    ),
}


@dataclass(frozen=True)
class BoltCaseConfig:
    """ボルトの転がり防止用ケースの寸法・配置パラメータ [m]."""

    model_name: str = 'bolt_case'
    center_x_m: float = 0.230
    center_y_m: float = 0.0325
    base_z_m: float = 0.0
    inner_length_x_m: float = 0.090
    inner_width_y_m: float = 0.140
    wall_thickness_m: float = 0.005
    wall_height_m: float = 0.018
    bottom_thickness_m: float = 0.002

    @property
    def outer_length_x_m(self) -> float:
        """ケース外寸 X [m] を返す."""
        return self.inner_length_x_m + 2.0 * self.wall_thickness_m

    @property
    def outer_width_y_m(self) -> float:
        """ケース外寸 Y [m] を返す."""
        return self.inner_width_y_m + 2.0 * self.wall_thickness_m

    @property
    def floor_z_m(self) -> float:
        """ケース底面の上側（ボルト載置面）の高さ Z [m] を返す."""
        return self.base_z_m + max(0.0, self.bottom_thickness_m)


@dataclass(frozen=True)
class CameraFovConfig:
    """オンハンドカメラの画角・姿勢計算用パラメータ."""

    robot_base_height_m: float = 0.131305
    rear_arm_length_m: float = 0.135
    forearm_length_m: float = 0.147
    mount_x_m: float = 0.108
    mount_y_m: float = 0.0
    mount_z_m: float = -0.015
    color_offset_x_m: float = 0.0
    color_offset_y_m: float = 0.0325
    color_offset_z_m: float = 0.0042
    pitch_rad: float = 0.490
    width_px: int = 640
    height_px: int = 480
    horizontal_fov_rad: float = 1.0471975512
    near_clip_m: float = 0.02
    fov_margin_px: float = 20.0
    robot_angles_deg: tuple[float, float, float, float] = (0.0, 25.0, -5.0, 0.0)


@dataclass(frozen=True)
class BoltSpawnConfig:
    """ランダムボルトスポーン条件パラメータ."""

    count: int = 5
    sizes: tuple[str, ...] = ('M6', 'M8', 'M10')
    materials: tuple[str, ...] = ('stainless', 'cast_iron')
    length_min_mm: float = 10.0
    length_max_mm: float = 30.0
    length_step_mm: float = 1.0
    wall_clearance_m: float = 0.004
    bolt_clearance_m: float = 0.006
    drop_clearance_m: float = 0.001
    steel_density_kg_m3: float = 0.0
    max_attempts_per_bolt: int = 120
    max_layout_retries: int = 20


@dataclass(frozen=True)
class SpawnedBolt:
    """スポーン対象の 1 本のボルト仕様とワールド座標ポーズ."""

    name: str
    size_name: str
    shaft_diameter_mm: float
    length_mm: float
    head_width_across_flats_mm: float
    head_height_mm: float
    x_m: float
    y_m: float
    z_m: float
    yaw_rad: float
    material_name: str = 'stainless'

    @property
    def total_length_m(self) -> float:
        """頭部を含むボルト全長 [m] を返す."""
        return (self.head_height_mm + self.length_mm) / 1000.0

    @property
    def head_across_corners_m(self) -> float:
        """六角頭部の対角距離 [m] を返す."""
        return (2.0 * self.head_width_across_flats_mm / math.sqrt(3.0)) / 1000.0

    @property
    def head_width_across_flats_m(self) -> float:
        """六角頭部の二面幅 [m] を返す."""
        return self.head_width_across_flats_mm / 1000.0

    def to_dict(self) -> dict[str, float | str]:
        """ログ・トピック配信用の辞書へ変換する."""
        return {
            'name': self.name,
            'size_name': self.size_name,
            'material_name': self.material_name,
            'shaft_diameter_mm': round(self.shaft_diameter_mm, 2),
            'length_mm': round(self.length_mm, 2),
            'head_width_across_flats_mm': round(self.head_width_across_flats_mm, 2),
            'head_height_mm': round(self.head_height_mm, 2),
            'x_m': round(self.x_m, 5),
            'y_m': round(self.y_m, 5),
            'z_m': round(self.z_m, 5),
            'yaw_rad': round(self.yaw_rad, 5),
        }


def compute_camera_pose_and_axes(
    camera_cfg: CameraFovConfig,
) -> tuple[
    tuple[float, float, float],
    tuple[float, float, float],
    tuple[float, float, float],
    tuple[float, float, float],
]:
    """
    ロボット関節角からオンハンドカメラのワールド位置と光学座標軸を計算する.

    戻り値は (camera_pos_m, x_opt_axis, y_opt_axis, z_opt_axis) で、
    x_opt は画像右方向、y_opt は画像下方向、z_opt は光軸方向を表す。
    """
    t1_rad = math.radians(camera_cfg.robot_angles_deg[0])
    t2_rad = math.radians(camera_cfg.robot_angles_deg[1])
    t3_rad = math.radians(camera_cfg.robot_angles_deg[2])

    c1 = math.cos(t1_rad)
    s1 = math.sin(t1_rad)
    r_link4_m = (
        camera_cfg.rear_arm_length_m * math.sin(t2_rad)
        + camera_cfg.forearm_length_m * math.cos(t3_rad)
    )
    link4_x_m = r_link4_m * c1
    link4_y_m = r_link4_m * s1
    link4_z_m = (
        camera_cfg.robot_base_height_m
        + camera_cfg.rear_arm_length_m * math.cos(t2_rad)
        - camera_cfg.forearm_length_m * math.sin(t3_rad)
    )

    mount_x_m = link4_x_m + camera_cfg.mount_x_m * c1 - camera_cfg.mount_y_m * s1
    mount_y_m = link4_y_m + camera_cfg.mount_x_m * s1 + camera_cfg.mount_y_m * c1
    mount_z_m = link4_z_m + camera_cfg.mount_z_m

    cp = math.cos(camera_cfg.pitch_rad)
    sp = math.sin(camera_cfg.pitch_rad)

    # camera_mount_link の基底ベクトル（+X: カメラ上, +Y: カメラ左, +Z: 筐体背面）
    x_mount = (cp * c1, cp * s1, -sp)
    y_mount = (-s1, c1, 0.0)
    z_mount = (sp * c1, sp * s1, cp)

    cam_x_m = (
        mount_x_m
        + camera_cfg.color_offset_x_m * x_mount[0]
        + camera_cfg.color_offset_y_m * y_mount[0]
        + camera_cfg.color_offset_z_m * z_mount[0]
    )
    cam_y_m = (
        mount_y_m
        + camera_cfg.color_offset_x_m * x_mount[1]
        + camera_cfg.color_offset_y_m * y_mount[1]
        + camera_cfg.color_offset_z_m * z_mount[1]
    )
    cam_z_m = (
        mount_z_m
        + camera_cfg.color_offset_x_m * x_mount[2]
        + camera_cfg.color_offset_y_m * y_mount[2]
        + camera_cfg.color_offset_z_m * z_mount[2]
    )

    x_opt = (s1, -c1, 0.0)
    y_opt = (-cp * c1, -cp * s1, sp)
    z_opt = (-sp * c1, -sp * s1, -cp)
    return (cam_x_m, cam_y_m, cam_z_m), x_opt, y_opt, z_opt


def project_world_point_to_image_px(
    point_m: tuple[float, float, float],
    camera_cfg: CameraFovConfig,
) -> tuple[float, float, float]:
    """ワールド座標 [m] をカメラ画像座標 (u_px, v_px) およびカメラ奥行き z_cam_m へ投影する."""
    cam_pos_m, x_opt, y_opt, z_opt = compute_camera_pose_and_axes(camera_cfg)
    dx_m = point_m[0] - cam_pos_m[0]
    dy_m = point_m[1] - cam_pos_m[1]
    dz_m = point_m[2] - cam_pos_m[2]

    xc_m = dx_m * x_opt[0] + dy_m * x_opt[1] + dz_m * x_opt[2]
    yc_m = dx_m * y_opt[0] + dy_m * y_opt[1] + dz_m * y_opt[2]
    zc_m = dx_m * z_opt[0] + dy_m * z_opt[1] + dz_m * z_opt[2]

    if zc_m <= 1e-9:
        return float('nan'), float('nan'), zc_m

    focal_px = (camera_cfg.width_px / 2.0) / math.tan(camera_cfg.horizontal_fov_rad / 2.0)
    u_px = focal_px * (xc_m / zc_m) + (camera_cfg.width_px / 2.0)
    v_px = focal_px * (yc_m / zc_m) + (camera_cfg.height_px / 2.0)
    return u_px, v_px, zc_m


def is_point_in_camera_fov(
    point_m: tuple[float, float, float],
    camera_cfg: CameraFovConfig,
    margin_px: float | None = None,
) -> bool:
    """ワールド座標点が指定マージン付きでカメラ画角内に収まるか判定する."""
    margin = camera_cfg.fov_margin_px if margin_px is None else margin_px
    u_px, v_px, zc_m = project_world_point_to_image_px(point_m, camera_cfg)
    if zc_m <= camera_cfg.near_clip_m or math.isnan(u_px) or math.isnan(v_px):
        return False
    return (
        margin <= u_px <= (camera_cfg.width_px - margin)
        and margin <= v_px <= (camera_cfg.height_px - margin)
    )


def get_bolt_3d_corners_m(
    x_m: float,
    y_m: float,
    floor_z_m: float,
    total_length_m: float,
    width_m: float,
    height_m: float,
    yaw_rad: float,
) -> list[tuple[float, float, float]]:
    """水平配置されたボルトの 3D バウンディングボックス 8 頂点 [m] を返す."""
    half_len_m = total_length_m / 2.0
    half_w_m = width_m / 2.0
    cos_y = math.cos(yaw_rad)
    sin_y = math.sin(yaw_rad)

    corners: list[tuple[float, float, float]] = []
    for sx_m in (-half_len_m, half_len_m):
        for sy_m in (-half_w_m, half_w_m):
            wx_m = x_m + sx_m * cos_y - sy_m * sin_y
            wy_m = y_m + sx_m * sin_y + sy_m * cos_y
            corners.append((wx_m, wy_m, floor_z_m))
            corners.append((wx_m, wy_m, floor_z_m + height_m))
    return corners


def is_bolt_in_camera_fov(
    bolt: SpawnedBolt,
    floor_z_m: float,
    camera_cfg: CameraFovConfig,
    margin_px: float | None = None,
) -> bool:
    """ボルトの 3D バウンディングボックス全 8 頂点がカメラ画角内に収まるか判定する."""
    corners = get_bolt_3d_corners_m(
        x_m=bolt.x_m,
        y_m=bolt.y_m,
        floor_z_m=floor_z_m,
        total_length_m=bolt.total_length_m,
        width_m=bolt.head_across_corners_m,
        height_m=bolt.head_width_across_flats_m,
        yaw_rad=bolt.yaw_rad,
    )
    return all(is_point_in_camera_fov(pt, camera_cfg, margin_px) for pt in corners)


def is_case_in_camera_fov(
    case_cfg: BoltCaseConfig,
    camera_cfg: CameraFovConfig,
    margin_px: float = 0.0,
) -> bool:
    """ボルトケース外形の全 8 頂点がカメラ画角内に収まるか判定する."""
    hx_m = case_cfg.outer_length_x_m / 2.0
    hy_m = case_cfg.outer_width_y_m / 2.0
    z_top_m = case_cfg.base_z_m + case_cfg.wall_height_m
    for dx_m in (-hx_m, hx_m):
        for dy_m in (-hy_m, hy_m):
            for wz_m in (case_cfg.base_z_m, z_top_m):
                pt = (case_cfg.center_x_m + dx_m, case_cfg.center_y_m + dy_m, wz_m)
                if not is_point_in_camera_fov(pt, camera_cfg, margin_px=margin_px):
                    return False
    return True


def check_obb_2d_overlap(
    box_a: tuple[float, float, float, float, float],
    box_b: tuple[float, float, float, float, float],
    clearance_m: float = 0.0,
) -> bool:
    """
    2 つの 2D 回転矩形 (cx_m, cy_m, half_x_m, half_y_m, yaw_rad) の重なりを分離軸定理で判定する.

    clearance_m > 0 を指定した場合、各辺を clearance_m / 2 だけ膨張させて干渉判定を行う。
    """
    half_clear_m = clearance_m / 2.0
    for first, second in ((box_a, box_b), (box_b, box_a)):
        cx1, cy1, hx1, hy1, yaw1 = first
        cx2, cy2, hx2, hy2, yaw2 = second
        c1, s1 = math.cos(yaw1), math.sin(yaw1)
        c2, s2 = math.cos(yaw2), math.sin(yaw2)
        dx = cx2 - cx1
        dy = cy2 - cy1

        axes = (
            (c1, s1, hx1 + half_clear_m),
            (-s1, c1, hy1 + half_clear_m),
        )
        for ax, ay, r1 in axes:
            dist = abs(dx * ax + dy * ay)
            r2 = (
                (hx2 + half_clear_m) * abs(c2 * ax + s2 * ay)
                + (hy2 + half_clear_m) * abs(-s2 * ax + c2 * ay)
            )
            if dist > r1 + r2:
                return False
    return True


def sample_bolt_length_mm(
    rng: random.Random,
    length_min_mm: float,
    length_max_mm: float,
    length_step_mm: float = 1.0,
) -> float:
    """指定範囲 [length_min_mm, length_max_mm] からランダムにボルト長さ [mm] を選ぶ."""
    if length_min_mm <= 0.0 or length_max_mm < length_min_mm:
        raise ValueError(
            f'長さ範囲が不正です: min={length_min_mm}, max={length_max_mm}'
        )
    if math.isclose(length_min_mm, length_max_mm):
        return float(length_min_mm)
    if length_step_mm > 0.0:
        num_steps = int(math.floor((length_max_mm - length_min_mm) / length_step_mm + 1e-9))
        step_index = rng.randint(0, max(0, num_steps))
        return round(length_min_mm + step_index * length_step_mm, 3)
    return rng.uniform(length_min_mm, length_max_mm)


def generate_random_bolts(
    case_cfg: BoltCaseConfig = BoltCaseConfig(),
    camera_cfg: CameraFovConfig = CameraFovConfig(),
    spawn_cfg: BoltSpawnConfig = BoltSpawnConfig(),
    seed: int | None = None,
) -> list[SpawnedBolt]:
    """
    ケース内かつカメラ画角内に収まるランダムなボルト群を生成する.

    重複・壁干渉・画角外配置を避けるため、OBB 干渉判定と 3D 画角投影チェックを行う。
    条件を満たす配置が見つからない場合は RuntimeError を送出する。
    """
    if spawn_cfg.count <= 0:
        raise ValueError(f'ボルト本数は 1 以上を指定してください: {spawn_cfg.count}')
    if not spawn_cfg.sizes:
        raise ValueError('ボルトサイズ候補が空です')
    if not spawn_cfg.materials:
        raise ValueError('ボルト材質候補が空です')

    specs: list[BoltSizeSpecMm] = []
    for raw_size in spawn_cfg.sizes:
        key = raw_size.strip().upper()
        if key not in BOLT_SIZE_SPECS_MM:
            supported = ', '.join(sorted(BOLT_SIZE_SPECS_MM.keys()))
            raise ValueError(f'未対応のボルトサイズです: {raw_size}（対応: {supported}）')
        specs.append(BOLT_SIZE_SPECS_MM[key])

    material_specs: list[BoltMaterialSpec] = []
    for raw_material in spawn_cfg.materials:
        mat_key = raw_material.strip().lower()
        if mat_key not in BOLT_MATERIAL_SPECS:
            supported_mat = ', '.join(sorted(BOLT_MATERIAL_SPECS.keys()))
            raise ValueError(
                f'未対応のボルト材質です: {raw_material}（対応: {supported_mat}）'
            )
        material_specs.append(BOLT_MATERIAL_SPECS[mat_key])

    rng = random.Random(seed)
    floor_z_m = case_cfg.floor_z_m
    half_inner_x_m = case_cfg.inner_length_x_m / 2.0
    half_inner_y_m = case_cfg.inner_width_y_m / 2.0

    for _layout_try in range(max(1, spawn_cfg.max_layout_retries)):
        sampled_items: list[tuple[BoltSizeSpecMm, float, BoltMaterialSpec]] = [
            (
                rng.choice(specs),
                sample_bolt_length_mm(
                    rng,
                    spawn_cfg.length_min_mm,
                    spawn_cfg.length_max_mm,
                    spawn_cfg.length_step_mm,
                ),
                rng.choice(material_specs),
            )
            for _ in range(spawn_cfg.count)
        ]
        # 大きいボルトから先に配置するとパッキング成功率が安定する
        sampled_items.sort(
            key=lambda item: item[0].head_height_mm + item[1],
            reverse=True,
        )

        placed_bolts: list[SpawnedBolt] = []
        placed_obbs: list[tuple[float, float, float, float, float]] = []
        all_placed = True

        for idx, (spec, length_mm, mat_spec) in enumerate(sampled_items, start=1):
            total_length_m = (spec.head_height_mm + length_mm) / 1000.0
            across_corners_m = spec.head_across_corners_mm / 1000.0
            across_flats_m = spec.head_width_across_flats_mm / 1000.0
            half_len_m = total_length_m / 2.0
            half_w_m = across_corners_m / 2.0
            spawn_z_m = floor_z_m + (across_flats_m / 2.0) + spawn_cfg.drop_clearance_m

            placed_one = False
            for _attempt in range(max(1, spawn_cfg.max_attempts_per_bolt)):
                yaw_rad = rng.uniform(-math.pi, math.pi)
                ext_x_m = half_len_m * abs(math.cos(yaw_rad)) + half_w_m * abs(math.sin(yaw_rad))
                ext_y_m = half_len_m * abs(math.sin(yaw_rad)) + half_w_m * abs(math.cos(yaw_rad))

                wall_clear_m = spawn_cfg.wall_clearance_m
                x_min_m = case_cfg.center_x_m - half_inner_x_m + ext_x_m + wall_clear_m
                x_max_m = case_cfg.center_x_m + half_inner_x_m - ext_x_m - wall_clear_m
                y_min_m = case_cfg.center_y_m - half_inner_y_m + ext_y_m + wall_clear_m
                y_max_m = case_cfg.center_y_m + half_inner_y_m - ext_y_m - wall_clear_m
                if x_min_m > x_max_m or y_min_m > y_max_m:
                    continue

                cand_x_m = rng.uniform(x_min_m, x_max_m)
                cand_y_m = rng.uniform(y_min_m, y_max_m)
                cand_obb = (cand_x_m, cand_y_m, half_len_m, half_w_m, yaw_rad)

                if any(
                    check_obb_2d_overlap(cand_obb, prev_obb, spawn_cfg.bolt_clearance_m)
                    for prev_obb in placed_obbs
                ):
                    continue

                bolt_name = (
                    f'bolt_{idx:02d}_{spec.size_name.lower()}_'
                    f'{int(round(length_mm))}mm_{mat_spec.material_name}'
                )
                candidate = SpawnedBolt(
                    name=bolt_name,
                    size_name=spec.size_name,
                    shaft_diameter_mm=spec.shaft_diameter_mm,
                    length_mm=length_mm,
                    head_width_across_flats_mm=spec.head_width_across_flats_mm,
                    head_height_mm=spec.head_height_mm,
                    x_m=cand_x_m,
                    y_m=cand_y_m,
                    z_m=spawn_z_m,
                    yaw_rad=yaw_rad,
                    material_name=mat_spec.material_name,
                )
                if not is_bolt_in_camera_fov(candidate, floor_z_m, camera_cfg):
                    continue

                placed_bolts.append(candidate)
                placed_obbs.append(cand_obb)
                placed_one = True
                break

            if not placed_one:
                all_placed = False
                break

        if all_placed:
            return placed_bolts

    raise RuntimeError(
        'ケース内かつカメラ画角内に全ボルトを干渉なく配置できませんでした。'
        'ケース寸法・本数・画角マージンを見直してください。'
    )


def _set_material_element(
    visual_elem: ET.Element,
    ambient_rgba: tuple[float, float, float, float],
    diffuse_rgba: tuple[float, float, float, float],
    specular_rgba: tuple[float, float, float, float],
    metalness: float | None = None,
    roughness: float | None = None,
) -> None:
    """SDF visual 要素にマテリアル（および任意で PBR 金属設定）を追加する."""
    material = ET.SubElement(visual_elem, 'material')
    ET.SubElement(material, 'ambient').text = ' '.join(f'{v:.3f}' for v in ambient_rgba)
    ET.SubElement(material, 'diffuse').text = ' '.join(f'{v:.3f}' for v in diffuse_rgba)
    ET.SubElement(material, 'specular').text = ' '.join(f'{v:.3f}' for v in specular_rgba)
    if metalness is not None and roughness is not None:
        pbr = ET.SubElement(material, 'pbr')
        metal = ET.SubElement(pbr, 'metal')
        ET.SubElement(metal, 'metalness').text = f'{metalness:.3f}'
        ET.SubElement(metal, 'roughness').text = f'{roughness:.3f}'


def _add_torsional_friction(
    friction_elem: ET.Element,
    coefficient: float,
    patch_radius_m: float,
) -> None:
    """SDF friction 要素にねじり摩擦（torsional）設定を追加する."""
    torsional = ET.SubElement(friction_elem, 'torsional')
    ET.SubElement(torsional, 'coefficient').text = f'{coefficient:.3f}'
    ET.SubElement(torsional, 'use_patch_radius').text = 'true'
    ET.SubElement(torsional, 'patch_radius').text = f'{patch_radius_m:.4f}'


def _add_box_visual_and_collision(
    link_elem: ET.Element,
    part_name: str,
    pose_xyz_rpy: tuple[float, float, float, float, float, float],
    size_xyz_m: tuple[float, float, float],
    rgba: tuple[float, float, float, float],
    mu: float = 1.0,
    ambient_rgba: tuple[float, float, float, float] | None = None,
    specular_rgba: tuple[float, float, float, float] = (0.15, 0.15, 0.15, 1.0),
    metalness: float | None = None,
    roughness: float | None = None,
    torsional_coeff: float | None = None,
    torsional_patch_radius_m: float = 0.005,
) -> None:
    """SDF リンク要素に直方体の collision と visual を追加する."""
    pose_str = ' '.join(f'{v:.6f}' for v in pose_xyz_rpy)
    size_str = ' '.join(f'{v:.6f}' for v in size_xyz_m)

    collision = ET.SubElement(link_elem, 'collision', {'name': f'{part_name}_collision'})
    ET.SubElement(collision, 'pose').text = pose_str
    col_geom = ET.SubElement(collision, 'geometry')
    col_box = ET.SubElement(col_geom, 'box')
    ET.SubElement(col_box, 'size').text = size_str
    surface = ET.SubElement(collision, 'surface')
    friction = ET.SubElement(surface, 'friction')
    ode = ET.SubElement(friction, 'ode')
    ET.SubElement(ode, 'mu').text = f'{mu:.3f}'
    ET.SubElement(ode, 'mu2').text = f'{mu:.3f}'
    if torsional_coeff is not None and torsional_coeff > 0.0:
        _add_torsional_friction(friction, torsional_coeff, torsional_patch_radius_m)

    visual = ET.SubElement(link_elem, 'visual', {'name': f'{part_name}_visual'})
    ET.SubElement(visual, 'pose').text = pose_str
    vis_geom = ET.SubElement(visual, 'geometry')
    vis_box = ET.SubElement(vis_geom, 'box')
    ET.SubElement(vis_box, 'size').text = size_str
    _set_material_element(
        visual_elem=visual,
        ambient_rgba=rgba if ambient_rgba is None else ambient_rgba,
        diffuse_rgba=rgba,
        specular_rgba=specular_rgba,
        metalness=metalness,
        roughness=roughness,
    )


def generate_bolt_case_sdf(case_cfg: BoltCaseConfig = BoltCaseConfig()) -> str:
    """転がり防止用ボルトケースの Gazebo Harmonic SDF (1.8) XML 文字列を生成する."""
    sdf = ET.Element('sdf', {'version': '1.8'})
    model = ET.SubElement(sdf, 'model', {'name': case_cfg.model_name})
    ET.SubElement(model, 'static').text = 'true'
    link = ET.SubElement(model, 'link', {'name': 'case_link'})

    outer_x_m = case_cfg.outer_length_x_m
    outer_y_m = case_cfg.outer_width_y_m
    wt_m = case_cfg.wall_thickness_m
    wh_m = case_cfg.wall_height_m
    bt_m = max(0.0, case_cfg.bottom_thickness_m)

    # 底板（明るいステンレス・暗い鋳鉄の双方に対して視認性を確保する中間マットグレー）
    if bt_m > 0.0:
        _add_box_visual_and_collision(
            link_elem=link,
            part_name='bottom_plate',
            pose_xyz_rpy=(0.0, 0.0, bt_m / 2.0, 0.0, 0.0, 0.0),
            size_xyz_m=(outer_x_m, outer_y_m, bt_m),
            rgba=(0.50, 0.54, 0.58, 1.0),
            mu=1.0,
        )

    wall_rgba = (0.30, 0.36, 0.44, 1.0)
    wall_z_center_m = wh_m / 2.0
    front_back_x_m = (case_cfg.inner_length_x_m + wt_m) / 2.0
    left_right_y_m = (case_cfg.inner_width_y_m + wt_m) / 2.0

    # 前後壁（X 軸側）
    _add_box_visual_and_collision(
        link_elem=link,
        part_name='wall_front',
        pose_xyz_rpy=(front_back_x_m, 0.0, wall_z_center_m, 0.0, 0.0, 0.0),
        size_xyz_m=(wt_m, outer_y_m, wh_m),
        rgba=wall_rgba,
        mu=1.0,
    )
    _add_box_visual_and_collision(
        link_elem=link,
        part_name='wall_back',
        pose_xyz_rpy=(-front_back_x_m, 0.0, wall_z_center_m, 0.0, 0.0, 0.0),
        size_xyz_m=(wt_m, outer_y_m, wh_m),
        rgba=wall_rgba,
        mu=1.0,
    )
    # 左右壁（Y 軸側）
    _add_box_visual_and_collision(
        link_elem=link,
        part_name='wall_left',
        pose_xyz_rpy=(0.0, left_right_y_m, wall_z_center_m, 0.0, 0.0, 0.0),
        size_xyz_m=(case_cfg.inner_length_x_m, wt_m, wh_m),
        rgba=wall_rgba,
        mu=1.0,
    )
    _add_box_visual_and_collision(
        link_elem=link,
        part_name='wall_right',
        pose_xyz_rpy=(0.0, -left_right_y_m, wall_z_center_m, 0.0, 0.0, 0.0),
        size_xyz_m=(case_cfg.inner_length_x_m, wt_m, wh_m),
        rgba=wall_rgba,
        mu=1.0,
    )

    ET.indent(sdf, space='  ')
    return '<?xml version="1.0"?>\n' + ET.tostring(sdf, encoding='unicode') + '\n'


def _compute_bolt_inertial_properties(
    bolt: SpawnedBolt,
    steel_density_kg_m3: float,
) -> tuple[float, float, tuple[float, float, float]]:
    """
    ボルトの質量 [kg]、重心 X 座標 [m]、および慣性モーメント (ixx, iyy, izz) [kg*m^2] を計算する.

    ボルトの幾何中心を原点とし、長手方向を +X 軸（頭部が -X 側、軸部が +X 側）とする。
    """
    head_k_m = bolt.head_height_mm / 1000.0
    head_s_m = bolt.head_width_across_flats_mm / 1000.0
    shaft_r_m = (bolt.shaft_diameter_mm / 1000.0) / 2.0
    shaft_l_m = bolt.length_mm / 1000.0
    total_l_m = head_k_m + shaft_l_m

    # 正六角柱の断面積: (sqrt(3) / 2) * s^2
    head_area_m2 = (math.sqrt(3.0) / 2.0) * head_s_m * head_s_m
    head_mass_kg = max(1e-4, steel_density_kg_m3 * head_area_m2 * head_k_m)
    shaft_mass_kg = max(1e-4, steel_density_kg_m3 * math.pi * shaft_r_m * shaft_r_m * shaft_l_m)
    total_mass_kg = head_mass_kg + shaft_mass_kg

    head_x_m = -total_l_m / 2.0 + head_k_m / 2.0
    shaft_x_m = -total_l_m / 2.0 + head_k_m + shaft_l_m / 2.0
    com_x_m = (head_mass_kg * head_x_m + shaft_mass_kg * shaft_x_m) / total_mass_kg

    # 頭部を等価円柱近似、軸部を円柱として平行軸の定理で合成
    head_eq_r_m = head_s_m / 2.0
    ixx_head = 0.5 * head_mass_kg * head_eq_r_m * head_eq_r_m
    iyy_head = (
        head_mass_kg * (3.0 * head_eq_r_m * head_eq_r_m + head_k_m * head_k_m) / 12.0
        + head_mass_kg * (head_x_m - com_x_m) ** 2
    )
    ixx_shaft = 0.5 * shaft_mass_kg * shaft_r_m * shaft_r_m
    iyy_shaft = (
        shaft_mass_kg * (3.0 * shaft_r_m * shaft_r_m + shaft_l_m * shaft_l_m) / 12.0
        + shaft_mass_kg * (shaft_x_m - com_x_m) ** 2
    )

    min_inertia = 1e-7
    ixx = max(min_inertia, ixx_head + ixx_shaft)
    iyy = max(min_inertia, iyy_head + iyy_shaft)
    izz = iyy
    return total_mass_kg, com_x_m, (ixx, iyy, izz)


def generate_bolt_sdf(
    bolt: SpawnedBolt,
    steel_density_kg_m3: float | None = None,
) -> str:
    """
    六角ボルト 1 本分の Gazebo Harmonic SDF (1.8) XML 文字列を生成する.

    六角頭部は 60 deg ずつ回転した 3 つの直方体で正確な正六角柱を構成し、
    stainless / cast_iron の各材質に応じた色・PBR 金属反射・密度を設定する。
    """
    mat_key = bolt.material_name.strip().lower()
    if mat_key not in BOLT_MATERIAL_SPECS:
        supported_mat = ', '.join(sorted(BOLT_MATERIAL_SPECS.keys()))
        raise ValueError(
            f'未対応のボルト材質です: {bolt.material_name}（対応: {supported_mat}）'
        )
    mat_spec = BOLT_MATERIAL_SPECS[mat_key]

    density_kg_m3 = (
        steel_density_kg_m3
        if (steel_density_kg_m3 is not None and steel_density_kg_m3 > 0.0)
        else mat_spec.density_kg_m3
    )

    head_k_m = bolt.head_height_mm / 1000.0
    head_s_m = bolt.head_width_across_flats_mm / 1000.0
    head_side_m = head_s_m / math.sqrt(3.0)
    shaft_r_m = (bolt.shaft_diameter_mm / 1000.0) / 2.0
    shaft_l_m = bolt.length_mm / 1000.0
    total_l_m = head_k_m + shaft_l_m

    head_x_m = -total_l_m / 2.0 + head_k_m / 2.0
    shaft_x_m = -total_l_m / 2.0 + head_k_m + shaft_l_m / 2.0

    mass_kg, com_x_m, (ixx, iyy, izz) = _compute_bolt_inertial_properties(
        bolt, density_kg_m3
    )

    sdf = ET.Element('sdf', {'version': '1.8'})
    model = ET.SubElement(sdf, 'model', {'name': bolt.name})
    ET.SubElement(model, 'static').text = 'false'
    link = ET.SubElement(model, 'link', {'name': 'bolt_link'})

    inertial = ET.SubElement(link, 'inertial')
    ET.SubElement(inertial, 'pose').text = f'{com_x_m:.6f} 0 0 0 0 0'
    ET.SubElement(inertial, 'mass').text = f'{mass_kg:.6f}'
    inertia = ET.SubElement(inertial, 'inertia')
    ET.SubElement(inertia, 'ixx').text = f'{ixx:.9f}'
    ET.SubElement(inertia, 'ixy').text = '0.0'
    ET.SubElement(inertia, 'ixz').text = '0.0'
    ET.SubElement(inertia, 'iyy').text = f'{iyy:.9f}'
    ET.SubElement(inertia, 'iyz').text = '0.0'
    ET.SubElement(inertia, 'izz').text = f'{izz:.9f}'

    # 六角頭部: X 軸まわりに 0, 60, 120 deg 回転させた 3 直方体の和で正六角柱を構成
    for idx, roll_deg in enumerate((0.0, 60.0, 120.0)):
        roll_rad = math.radians(roll_deg)
        _add_box_visual_and_collision(
            link_elem=link,
            part_name=f'hex_head_{idx}',
            pose_xyz_rpy=(head_x_m, 0.0, 0.0, roll_rad, 0.0, 0.0),
            size_xyz_m=(head_k_m, head_side_m, head_s_m),
            rgba=mat_spec.diffuse_rgba,
            mu=0.9,
            ambient_rgba=mat_spec.ambient_rgba,
            specular_rgba=mat_spec.specular_rgba,
            metalness=mat_spec.metalness,
            roughness=mat_spec.roughness,
            torsional_coeff=1.0,
            torsional_patch_radius_m=0.005,
        )

    # 円柱軸部: Z 軸円柱を Y 軸まわりに +90 deg 回転して +X 方向へ配置
    shaft_pose = f'{shaft_x_m:.6f} 0.000000 0.000000 0.000000 {math.pi / 2.0:.6f} 0.000000'
    shaft_col = ET.SubElement(link, 'collision', {'name': 'shaft_collision'})
    ET.SubElement(shaft_col, 'pose').text = shaft_pose
    col_geom = ET.SubElement(shaft_col, 'geometry')
    col_cyl = ET.SubElement(col_geom, 'cylinder')
    ET.SubElement(col_cyl, 'radius').text = f'{shaft_r_m:.6f}'
    ET.SubElement(col_cyl, 'length').text = f'{shaft_l_m:.6f}'
    surface = ET.SubElement(shaft_col, 'surface')
    friction = ET.SubElement(surface, 'friction')
    ode = ET.SubElement(friction, 'ode')
    ET.SubElement(ode, 'mu').text = '0.900'
    ET.SubElement(ode, 'mu2').text = '0.900'
    _add_torsional_friction(friction, coefficient=1.0, patch_radius_m=0.005)

    shaft_vis = ET.SubElement(link, 'visual', {'name': 'shaft_visual'})
    ET.SubElement(shaft_vis, 'pose').text = shaft_pose
    vis_geom = ET.SubElement(shaft_vis, 'geometry')
    vis_cyl = ET.SubElement(vis_geom, 'cylinder')
    ET.SubElement(vis_cyl, 'radius').text = f'{shaft_r_m:.6f}'
    ET.SubElement(vis_cyl, 'length').text = f'{shaft_l_m:.6f}'
    _set_material_element(
        visual_elem=shaft_vis,
        ambient_rgba=mat_spec.ambient_rgba,
        diffuse_rgba=mat_spec.diffuse_rgba,
        specular_rgba=mat_spec.specular_rgba,
        metalness=mat_spec.metalness,
        roughness=mat_spec.roughness,
    )

    ET.indent(sdf, space='  ')
    return '<?xml version="1.0"?>\n' + ET.tostring(sdf, encoding='unicode') + '\n'


ARUCO_DICT_MAP: dict[str, int] = {
    'DICT_4X4_50': cv2.aruco.DICT_4X4_50,
    'DICT_4X4_100': cv2.aruco.DICT_4X4_100,
    'DICT_4X4_250': cv2.aruco.DICT_4X4_250,
    'DICT_5X5_50': cv2.aruco.DICT_5X5_50,
    'DICT_5X5_100': cv2.aruco.DICT_5X5_100,
    'DICT_6X6_50': cv2.aruco.DICT_6X6_50,
    'DICT_6X6_100': cv2.aruco.DICT_6X6_100,
    'DICT_ARUCO_ORIGINAL': cv2.aruco.DICT_ARUCO_ORIGINAL,
}


@dataclass(frozen=True)
class ArucoMarkerSpec:
    """作業面上に別体配置する ArUco マーカプレートの仕様とワールド座標ポーズ."""

    model_name: str
    marker_id: int
    x_m: float
    y_m: float
    z_m: float = 0.0
    yaw_rad: float = 0.0
    dict_name: str = 'DICT_4X4_50'
    marker_size_m: float = 0.025
    quiet_zone_m: float = 0.003
    plate_thickness_m: float = 0.001

    @property
    def plate_size_m(self) -> float:
        """白余白を含むマーカプレート外寸 [m] を返す."""
        return self.marker_size_m + 2.0 * max(0.0, self.quiet_zone_m)

    @property
    def surface_z_m(self) -> float:
        """マーカ印刷面の高さ Z [m] を返す."""
        return self.z_m + max(0.0, self.plate_thickness_m)

    def to_dict(self) -> dict[str, float | int | str]:
        """ログ・トピック配信用の辞書へ変換する."""
        return {
            'model_name': self.model_name,
            'marker_id': self.marker_id,
            'dict_name': self.dict_name,
            'marker_size_m': round(self.marker_size_m, 5),
            'x_m': round(self.x_m, 5),
            'y_m': round(self.y_m, 5),
            'z_m': round(self.z_m, 5),
            'surface_z_m': round(self.surface_z_m, 5),
            'yaw_rad': round(self.yaw_rad, 5),
        }


def generate_aruco_marker_grid(
    dict_name: str,
    marker_id: int,
) -> list[list[int]]:
    """指定 ArUco 辞書・ID の 2 値セルグリッド（0: 黒, 1: 白）を返す."""
    key = dict_name.strip().upper()
    if key not in ARUCO_DICT_MAP:
        supported = ', '.join(sorted(ARUCO_DICT_MAP.keys()))
        raise ValueError(f'未対応の ArUco 辞書名です: {dict_name}（対応: {supported}）')
    aruco_dict = cv2.aruco.getPredefinedDictionary(ARUCO_DICT_MAP[key])
    grid_n = int(aruco_dict.markerSize) + 2
    img = cv2.aruco.generateImageMarker(aruco_dict, int(marker_id), grid_n)
    return [[1 if int(img[r, c]) > 127 else 0 for c in range(grid_n)] for r in range(grid_n)]


def is_aruco_marker_in_camera_fov(
    marker: ArucoMarkerSpec,
    camera_cfg: CameraFovConfig,
    margin_px: float | None = None,
) -> bool:
    """マーカプレート四隅（ArUco マーカ）がすべてカメラ画角内に収まるか判定する."""
    half_m = marker.plate_size_m / 2.0
    cos_y = math.cos(marker.yaw_rad)
    sin_y = math.sin(marker.yaw_rad)
    z_m = marker.surface_z_m
    for lx_m in (-half_m, half_m):
        for ly_m in (-half_m, half_m):
            wx_m = marker.x_m + lx_m * cos_y - ly_m * sin_y
            wy_m = marker.y_m + lx_m * sin_y + ly_m * cos_y
            if not is_point_in_camera_fov((wx_m, wy_m, z_m), camera_cfg, margin_px=margin_px):
                return False
    return True


def generate_aruco_marker_sdf(marker: ArucoMarkerSpec) -> str:
    """
    幾何学セル構成による ArUco マーカプレートの Gazebo SDF (1.8) XML 文字列を生成する.

    外部テクスチャに依存しないため Gazebo Fortress / Harmonic の双方で鮮明に表示される。
    """
    if marker.marker_size_m <= 0.0:
        raise ValueError(f'marker_size_m は正の値である必要があります: {marker.marker_size_m}')
    if marker.plate_thickness_m <= 0.0:
        raise ValueError(
            f'plate_thickness_m は正の値である必要があります: {marker.plate_thickness_m}'
        )

    grid = generate_aruco_marker_grid(marker.dict_name, marker.marker_id)
    grid_n = len(grid)
    cell_m = marker.marker_size_m / float(grid_n)
    cell_h_m = 0.0002
    plate_size_m = marker.plate_size_m
    plate_h_m = marker.plate_thickness_m

    sdf = ET.Element('sdf', {'version': '1.8'})
    model = ET.SubElement(sdf, 'model', {'name': marker.model_name})
    ET.SubElement(model, 'static').text = 'true'
    link = ET.SubElement(model, 'link', {'name': 'marker_link'})

    # 白余白（クワイエットゾーン）付きベースプレート
    _add_box_visual_and_collision(
        link_elem=link,
        part_name='base_plate',
        pose_xyz_rpy=(0.0, 0.0, plate_h_m / 2.0, 0.0, 0.0, 0.0),
        size_xyz_m=(plate_size_m, plate_size_m, plate_h_m),
        rgba=(0.96, 0.96, 0.96, 1.0),
        mu=1.0,
        ambient_rgba=(0.96, 0.96, 0.96, 1.0),
        specular_rgba=(0.02, 0.02, 0.02, 1.0),
        metalness=0.0,
        roughness=0.95,
    )
    base_vis = link.find("./visual[@name='base_plate_visual']")
    if base_vis is not None:
        ET.SubElement(base_vis, 'cast_shadows').text = 'false'

    # 上方 (+Z) から見て非反転となるよう、col を +X、row を -Y に配置した黒セル群
    z_cell_m = plate_h_m + cell_h_m / 2.0
    cell_size_str = f'{cell_m:.6f} {cell_m:.6f} {cell_h_m:.6f}'
    for row in range(grid_n):
        for col in range(grid_n):
            if grid[row][col] != 0:
                continue
            x_cell_m = -marker.marker_size_m / 2.0 + (col + 0.5) * cell_m
            y_cell_m = marker.marker_size_m / 2.0 - (row + 0.5) * cell_m
            vis = ET.SubElement(link, 'visual', {'name': f'cell_{row}_{col}_visual'})
            ET.SubElement(vis, 'cast_shadows').text = 'false'
            ET.SubElement(vis, 'pose').text = (
                f'{x_cell_m:.6f} {y_cell_m:.6f} {z_cell_m:.6f} 0.000000 0.000000 0.000000'
            )
            geom = ET.SubElement(vis, 'geometry')
            box = ET.SubElement(geom, 'box')
            ET.SubElement(box, 'size').text = cell_size_str
            _set_material_element(
                visual_elem=vis,
                ambient_rgba=(0.02, 0.02, 0.02, 1.0),
                diffuse_rgba=(0.02, 0.02, 0.02, 1.0),
                specular_rgba=(0.01, 0.01, 0.01, 1.0),
                metalness=0.0,
                roughness=0.95,
            )

    ET.indent(sdf, space='  ')
    return '<?xml version="1.0"?>\n' + ET.tostring(sdf, encoding='unicode') + '\n'
