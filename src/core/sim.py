import pybullet as p, pybullet_data
import math

# 기본 상수
DT = 1/240.0
OMEGA_CAP = math.pi/8

def connect(gui=False):
    """GUI/DIRECT 연결 + 평면 + r2d2 로드 + 좌/우 바퀴 인덱스 리스트 반환"""
    if p.isConnected():
        p.disconnect()
    cid = p.connect(p.GUI if gui else p.DIRECT)
    assert cid >= 0, "PyBullet connect failed"

    # 물리 / 환경 기본 설정
    p.setGravity(0, 0, -9.81)
    p.setTimeStep(DT)
    p.setAdditionalSearchPath(pybullet_data.getDataPath())
    p.setPhysicsEngineParameter(numSolverIterations=200, contactSlop=0.001, contactERP=0.2)

    # 바닥 평면
    plane = p.loadURDF("plane.urdf")
    p.changeDynamics(plane, -1,
                     lateralFriction=1.0,
                     spinningFriction=0.0,
                     rollingFriction=0.0,
                     restitution=0.0)

    # ── r2d2 로드 (수정된 URDF 사용) ─────────────────────────────
    robot = p.loadURDF(
        "/content/drive/MyDrive/Colab Notebooks/Robot_Simulation/urdf/r2d2.urdf",
        [0, 0, 0.7]
    )

    # 조인트 인덱스 스캔
    name2idx = {p.getJointInfo(robot, j)[1].decode(): j for j in range(p.getNumJoints(robot))}

    # 좌/우 바퀴 그룹 수집
    left_joints, right_joints = [], []
    for nm, idx in name2idx.items():
        low = nm.lower()
        if "wheel" in low and "left" in low:
            left_joints.append(idx)
        elif "wheel" in low and "right" in low:
            right_joints.append(idx)

    left_joints.sort()
    right_joints.sort()

    if len(left_joints) == 0 or len(right_joints) == 0:
        raise RuntimeError(f"r2d2 wheel joints not found. Found={list(name2idx.keys())}")

    print(f"[OK] r2d2 loaded. left={left_joints}, right={right_joints}")

    # ── Dynamics 튜닝 ─────────────────────────────────────────────
    # 1) 휠 4개 (그립↑ / rolling↓)
    for link in (left_joints + right_joints):
        p.changeDynamics(robot, link,
                         lateralFriction=1.6,
                         spinningFriction=0.10,
                         rollingFriction=0.002,
                         restitution=0.0)

    # 2) 캐스터 류 (있다면): 회전 방해 최소화
    for nm, idx in name2idx.items():
        if "caster" in nm.lower():
            p.changeDynamics(robot, idx,
                             lateralFriction=0.15,
                             rollingFriction=0.0005,
                             spinningFriction=0.0,
                             restitution=0.0)

    # 3) 본체: 튕김 방지 + 안정성 확보
    p.changeDynamics(robot, -1,
                     lateralFriction=0.8,
                     rollingFriction=0.0,
                     spinningFriction=0.0,
                     restitution=0.0)

    return robot, left_joints, right_joints


def base_pose(robot):
    """기체의 (x,y,z)와 yaw(라디안) 반환"""
    pos, orn = p.getBasePositionAndOrientation(robot)
    yaw = p.getEulerFromQuaternion(orn)[2]
    # 프로젝트 기준으로 -90° 보정
    yaw -= math.pi/2
    yaw = wrap(yaw)
    return pos, yaw

def step_n(n: int):
    """시뮬레이션 n스텝 실행"""
    for _ in range(int(n)):
        p.stepSimulation()

def wrap(a):
    return (a + math.pi) % (2*math.pi) - math.pi


def clamp_omega(omega):
    """회전각속도 제한(지침: |ω| <= π/8)"""
    return max(-OMEGA_CAP, min(OMEGA_CAP, omega))
