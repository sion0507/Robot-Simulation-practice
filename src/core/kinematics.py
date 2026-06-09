# 기구 파라미터 (config로 빼도 됨)
R = 0.035
L = 0.72 # L실제 값은 0.44 근데 현재 환경에서 회전을 위해 맞춘값 = 0.72
# urdf 보면서 구한 값들임 각 link 들의 최종 위치 구할때 그 link까지의 모든 joint 위치 변화 합 더해서 구해야함 이때 중간에 회전이 있다면 회전까지 포함시켜서 구해야함
# 앞의 회전은 그 단계에 영향을 주는게 아니라 이후 단게의 joint에 영향을 주어서 그 joint에 회전을 적용하고 위치변화 구해야함
OMEGA_SIGN = -1.0   # r2d2용: +omega 명령이 실제로 -yaw면 -1로 r2d2 -> 회전 축이 뒤틀려 있음 omega 양수로 줄때 음의 회전을 하기에 그걸 보정하는거


def v_omega_to_wheels(v, omega, for_r2d2 = True, for_odom=False):
    """선속도 v, 회전각속도 omega → (왼쪽, 오른쪽) 바퀴 각속도(rad/s)"""
    omega_eff = omega
    if not for_odom:
      if for_r2d2:
        omega_eff = OMEGA_SIGN * omega  # 모터 명령용만 보정
    v_l = v - (L/2)*omega_eff
    v_r = v + (L/2)*omega_eff
    w_l = v_l / R
    w_r = v_r / R
    return w_l, w_r
