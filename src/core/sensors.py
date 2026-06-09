import pybullet as p
import numpy as np
import math

class FakeLidar:
    def __init__(self, robot, fov_deg=180, n_rays=61, max_range=2.0, z_offset=0.1):
        self.robot = robot
        self.fov = math.radians(fov_deg)
        self.n = n_rays
        self.max_r = max_range
        self.z_off = z_offset

        # 각도들 (−FOV/2 ~ +FOV/2)
        self.angles = np.linspace(-self.fov/2, self.fov/2, self.n)

    @staticmethod
    def wrap(a):
        return (a + math.pi) % (2*math.pi) - math.pi


    def scan(self):
        """레이 시작점을 본체 앞쪽으로 0.22m 당겨 자기-히트 없이 (거리, 히트점) 계산."""
        BODY_CLEAR = 0.22  # 본체 반경보다 살짝 크게
        pos, orn = p.getBasePositionAndOrientation(self.robot)
        yaw = p.getEulerFromQuaternion(orn)[2]
        # 프로젝트 전방=-Y 보정
        yaw -= math.pi/2
        yaw = self.wrap(yaw)

        origin = np.array(pos) + np.array([0, 0, self.z_off])

        dists, hits = [], []
        for a in self.angles:
            global_angle = yaw + a
            dir_vec = np.array([math.cos(global_angle), math.sin(global_angle), 0.0])

            start = origin + dir_vec * BODY_CLEAR           # ★ 본체 앞쪽에서 시작
            to    = start + dir_vec * (self.max_r - BODY_CLEAR)

            r = p.rayTest(start, to)[0]
            hit_id  = r[0]
            hit_pos = np.array(r[3])
            if hit_id < 0:
                # 히트 없음 → 레이 끝점까지
                dist = self.max_r
                hit_pt = to
            else:
                dist = BODY_CLEAR + float(r[2]) * (self.max_r - BODY_CLEAR)
                hit_pt = hit_pos

            dists.append(float(min(self.max_r, max(0.0, dist))))
            hits.append(hit_pt)

        return np.array(dists), np.array(hits)

# --- Front camera + color-based target detection ---------------------------------

def capture_front_rgb(
    robot,
    width: int = 320,
    height: int = 240,
    fov_deg: float = 60.0,
    near: float = 0.01,
    far: float = 5.0,
    cam_height: float = 0.3,
    cam_forward: float = 0.22,
):
    """
    로봇 본체 기준 '앞을 바라보는' 전방 카메라 RGB 이미지 캡처.

    반환:
        rgb: np.uint8 (H, W, 3), RGB 이미지
    """
    # 1) 로봇 기준 pose 읽기
    pos, orn = p.getBasePositionAndOrientation(robot)
    yaw = p.getEulerFromQuaternion(orn)[2]

    # 프로젝트 기준 yaw 보정(-90°)과 wrap을 동일하게 적용
    yaw -= math.pi / 2.0
    yaw = (yaw + math.pi) % (2 * math.pi) - math.pi

    pos = np.array(pos, dtype=float)
    up = np.array([0.0, 0.0, 1.0], dtype=float)
    forward = np.array([math.cos(yaw), math.sin(yaw), 0.0], dtype=float)

    # 2) 카메라 eye / target 설정
    # eye: 로봇 중심에서 앞쪽 cam_forward만큼, 위로 cam_height만큼
    eye = pos + forward * cam_forward + up * cam_height
    
    # target: 로봇 앞 1m 지점(지면 높이 기준)
    target = pos + forward * (cam_forward + 1.0)

    view = p.computeViewMatrix(
        cameraEyePosition=eye,
        cameraTargetPosition=target,
        cameraUpVector=up,
    )
    aspect = width / float(height)
    proj = p.computeProjectionMatrixFOV(
        fov=fov_deg,
        aspect=aspect,
        nearVal=near,
        farVal=far,
    )

    renderer = p.ER_TINY_RENDERER
    flags = p.ER_NO_SEGMENTATION_MASK

    _, _, px, _, _ = p.getCameraImage(
        width=width,
        height=height,
        viewMatrix=view,
        projectionMatrix=proj,
        renderer=renderer,
        flags=flags,
    )

    # px: (H*W, 4) 또는 (H, W, 4) → (H, W, 3) RGB
    rgb = np.reshape(px, (height, width, 4))[:, :, :3].astype(np.uint8)
    return rgb


def _rgb_to_hsv_image(rgb: np.ndarray):
    """
    uint8 RGB(H,W,3) → HSV(H_deg,S,V), 각각 ndarray(H,W)

    H: 0~360 (degrees)
    S,V: 0~1
    """
    rgb_f = rgb.astype(np.float32) / 255.0 # rgb 0~1값으로 정규화
    r = rgb_f[..., 0] # 앞에 H, W 는 유지하면서 첫번째꺼 선택
    g = rgb_f[..., 1]
    b = rgb_f[..., 2]

    cmax = np.max(rgb_f, axis=-1) # R,G,B 중 가장 큰 값(결과 사이즈 = H, W)
    cmin = np.min(rgb_f, axis=-1) # R,G,B 중 가장 작은 값
    delta = cmax - cmin # 색의 최대 강도 차이 -> h, s, v 정의하는데 이용

    H = np.zeros_like(cmax, dtype=np.float32) # H, W 사이즈 배열 0으로 초기화

    mask = delta > 1e-6 # delta 매트릭스에서 0 근처의 작은값 = false 나머지 true(0 = r,g,b가 다 비슷함 = 회색=hue가 의미없어서false)
    mask_r = (cmax == r) & mask # mask가 true인 셀들 중에서 camx로 선택된 값이 r에서 나온값인 것들만 true
    mask_g = (cmax == g) & mask
    mask_b = (cmax == b) & mask

    # Hue 계산 (0~6) → 0~360°
    H[mask_r] = ((g[mask_r] - b[mask_r]) / delta[mask_r]) % 6.0
    H[mask_g] = ((b[mask_g] - r[mask_g]) / delta[mask_g]) + 2.0
    H[mask_b] = ((r[mask_b] - g[mask_b]) / delta[mask_b]) + 4.0
    H *= 60.0
    H[~mask] = 0.0  # delta=0 (무채색)는 H 정의 애매 → 0으로 둠

    S = np.zeros_like(cmax, dtype=np.float32)
    nonzero = cmax > 1e-6
    S[nonzero] = delta[nonzero] / cmax[nonzero]

    V = cmax
    return H, S, V


def detect_blue_target(
    rgb: np.ndarray,
    h_range=(200.0, 260.0),
    s_min: float = 0.3,
    v_min: float = 0.2,
    min_area_frac: float = 0.001,
):
    """
    RGB 이미지에서 '파란 타깃'의 중심과 크기를 추정.

    입력:
        rgb: np.uint8 (H, W, 3) RGB 이미지

    반환:
        found: bool          # 타깃 충분히 크면 True
        cx, cy: float | None # 타깃 중심 픽셀 좌표 (x:열, y:행)
        area_frac: float     # 전체 픽셀 중 파란 마스크 비율 (0~1)
    """
    H, S, V = _rgb_to_hsv_image(rgb)

    # 파란색 영역 threshold (Hue 200~260°, 채도·밝기 조건)
    mask = (H >= h_range[0]) & (H <= h_range[1]) & (S >= s_min) & (V >= v_min)

    area_frac = float(mask.mean()) # mask.mean() --> 1인 셀수 / 전체 셀수 가됨(mask 매트릭스 자체가 1,0 임)
    if area_frac < min_area_frac: # 너무 작은 비율로 셀들이 탐지되면 무시, 오류 검출 용
        return False, None, None, 0.0

    ys, xs = np.where(mask) # true인 행들 인덱스 반환, 행 인덱스, 열 인덱스 따로
    cx = float(xs.mean())
    cy = float(ys.mean())
    return True, cx, cy, area_frac


