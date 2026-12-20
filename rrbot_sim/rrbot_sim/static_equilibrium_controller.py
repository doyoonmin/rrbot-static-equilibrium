#!/usr/bin/env python3
"""2관절 평면 로봇팔이 1 kg 상자에 닿은 뒤 힘의 평형을 유지하는 토크 제어 노드.

단계 (시간은 노드가 첫 joint_states를 받은 시점부터, 시뮬레이션 시간 기준)
  1. 0-3 s : 상자 왼쪽 위 허공으로 이동 (관절 공간 코사인 궤적, PD + 중력 보상)
  2. 3-6 s : 팔을 펴서 상자 왼쪽 옆면에 밀착 (같은 제어)
  3. 6 s~  : 수평 방향 접촉력 유지, tau = J_x^T F + g(q)

관절 각도 규약 (회전축 +y): 말단 위치는 joint1 기준
  x = l1 cos(q1) + l2 cos(q1 + q2)
  z = -(l1 sin(q1) + l2 sin(q1 + q2))
"""

import numpy as np
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import JointState
from std_msgs.msg import Float64MultiArray

G = 9.81

# 관절 공간 경유점 (rad)
Q_HOME = np.array([0.0, 0.0])
Q_ABOVE = np.array([-0.3, 2.0])        # 상자 윗면을 피해 왼쪽 위로
Q_CONTACT = np.array([0.0, np.pi / 2])  # 말단이 상자 왼쪽 옆면 중앙에 닿는 자세

T_APPROACH = 3.0  # 1단계 시간 (s)
T_CONTACT = 3.0   # 2단계 시간 (s)


def cosine_interp(q_start, q_end, t, duration):
    """0에서 duration까지 속도가 0에서 시작해 0으로 끝나는 코사인 보간."""
    if t >= duration:
        return q_end
    s = (1.0 - np.cos(np.pi * t / duration)) / 2.0
    return q_start + (q_end - q_start) * s


class StaticEquilibriumController(Node):

    def __init__(self):
        super().__init__('static_equilibrium_controller')

        def param(name, default):
            return self.declare_parameter(name, default).value

        # 모델 값: models/rrbot/model.sdf와 같아야 함
        self.l1 = param('l1', 0.9)
        self.l2 = param('l2', 0.5)
        self.m1 = param('m1', 2.0)
        self.m2 = param('m2', 1.0)

        # 접촉 조건: models/cardboard_box/model.sdf와 같아야 함
        self.f_push = param('push_force', 2.0)      # N, +x 방향
        self.m_box = param('box_mass', 1.0)         # kg
        self.mu_box = param('box_friction', 0.35)

        self.kp = np.array([param('kp1', 60.0), param('kp2', 15.0)])
        self.kd = np.array([param('kd1', 5.0), param('kd2', 1.0)])
        self.tau_limit = param('torque_limit', 100.0)

        f_static_max = self.mu_box * self.m_box * G
        self.get_logger().info(
            f'미는 힘 {self.f_push:.2f} N, 최대 정지 마찰력 {f_static_max:.2f} N '
            f'(mu={self.mu_box}, m={self.m_box} kg)')
        if self.f_push >= f_static_max:
            self.get_logger().warn('미는 힘이 최대 정지 마찰력 이상이라 상자가 미끄러질 수 있습니다.')

        self.cmd_pub = self.create_publisher(Float64MultiArray, '/effort_controller/commands', 10)
        self.create_subscription(JointState, '/joint_states', self.on_joint_state, 10)

        self.t0 = None
        self.last_log = -1.0

    def now(self):
        return self.get_clock().now().nanoseconds * 1e-9

    def jacobian_x(self, q):
        """말단 x 좌표의 관절 미분 [dx/dq1, dx/dq2]."""
        s1, s12 = np.sin(q[0]), np.sin(q[0] + q[1])
        return np.array([-self.l1 * s1 - self.l2 * s12, -self.l2 * s12])

    def gravity(self, q):
        """중력 토크 g(q) = dV/dq. 링크 질량중심은 각 링크의 가운데."""
        c1, c12 = np.cos(q[0]), np.cos(q[0] + q[1])
        g1 = -((self.m1 * self.l1 / 2 + self.m2 * self.l1) * G * c1
               + self.m2 * self.l2 / 2 * G * c12)
        g2 = -(self.m2 * self.l2 / 2 * G * c12)
        return np.array([g1, g2])

    def end_effector(self, q):
        x = self.l1 * np.cos(q[0]) + self.l2 * np.cos(q[0] + q[1])
        z = -(self.l1 * np.sin(q[0]) + self.l2 * np.sin(q[0] + q[1]))
        return x, z

    def on_joint_state(self, msg: JointState):
        if 'joint1' not in msg.name or 'joint2' not in msg.name:
            return
        idx = [msg.name.index('joint1'), msg.name.index('joint2')]
        q = np.array([msg.position[i] for i in idx])
        dq = np.array([msg.velocity[i] if i < len(msg.velocity) else 0.0 for i in idx])

        now = self.now()
        if self.t0 is None:
            self.t0 = now
        t = now - self.t0

        if t < T_APPROACH:
            phase = '[1단계] 상자 왼쪽 위로 이동'
            q_ref = cosine_interp(Q_HOME, Q_ABOVE, t, T_APPROACH)
        elif t < T_APPROACH + T_CONTACT:
            phase = '[2단계] 상자 옆면에 밀착'
            q_ref = cosine_interp(Q_ABOVE, Q_CONTACT, t - T_APPROACH, T_CONTACT)
        else:
            phase = '[3단계] 정적 평형 (미는 힘 유지)'
            q_ref = None

        if q_ref is not None:
            tau = self.kp * (q_ref - q) - self.kd * dq + self.gravity(q)
        else:
            tau = self.jacobian_x(q) * self.f_push + self.gravity(q)

        tau = np.clip(tau, -self.tau_limit, self.tau_limit)
        self.cmd_pub.publish(Float64MultiArray(data=[float(tau[0]), float(tau[1])]))

        if now - self.last_log >= 1.0:
            x, z = self.end_effector(q)
            self.get_logger().info(
                f'{phase} | t={t:5.2f} s | tau1={tau[0]:7.2f} N·m, tau2={tau[1]:6.2f} N·m '
                f'| 말단 x={x:.3f} m, z={z:.3f} m (joint1 기준)')
            self.last_log = now


def main(args=None):
    rclpy.init(args=args)
    node = StaticEquilibriumController()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
