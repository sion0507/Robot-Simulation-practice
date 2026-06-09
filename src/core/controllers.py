import pybullet as p

def set_wheel_angular_group(robot, left_joints, right_joints,
                            w_l, w_r, max_torque=80.0):
    # 좌/우 그룹에 동일 속도 명령
    for j in left_joints:
        p.setJointMotorControl2(robot, j, p.VELOCITY_CONTROL,
                                targetVelocity=w_l, force=max_torque)
    for j in right_joints:
        p.setJointMotorControl2(robot, j, p.VELOCITY_CONTROL,
                                targetVelocity=w_r, force=max_torque)
  # 원하는 속도까지 조정, 위치까지 조정, 토크 조정등 다양한 옵션 존재, force = 목표 각속도까지 올리는데 사용할 힘(모터의 최대 출력)
  # 원래 이륜구동이면 양쪽 바퀴 한개씩만 각속도 주면 되는데 상황이 바뀜 rd2d--> 바퀴는 4개인데 두개의 바퀴에 동일 각속도를 주어 이륜처럼 운동하게 함