#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
Xbox 手柄遥操作节点

摇杆 → 末端目标速度 → 积分成 xyz → 发布 geometry_msgs/Point 到 /delta_arm/target_xyz
（由 ros2_ws 里的逆解节点 Kinematics_node 订阅后算出关节角并下发给底层）

映射（按实测方向）：
  左摇杆 X（右=+1）→ 末端 x 正方向
  左摇杆 Y（上=-1）→ 末端 y 正方向（所以取反：上推 → +y）
  右摇杆 Y（上=-1）→ 末端 z 负方向（z 向下为正，所以上推 → 平台抬升）
  松开摇杆 → 速度为 0，目标保持不动
  A → 回 home；Y → 打印当前目标；START → 退出节点；LB 精细(×0.25)；RB 加速(×2)

运行：
  ros2 run Kinematics xbox_teleop
  ros2 run Kinematics xbox_teleop --ros-args -p dry_run:=true      # 只打印不发布
  ros2 run Kinematics xbox_teleop --ros-args -p max_speed_xy:=40.0 -p max_speed_z:=25.0
  python3 xbox_teleop.py --selftest                                # 只验证映射方向，不需要手柄/ROS
"""

import math
import os
import sys

# —— 映射参数（方向约定）——
# 轴索引默认按你的 Xbox 360：0=左X 1=左Y 2=LT 3=右X 4=右Y 5=RT
AXIS_LX_DEFAULT = 0
AXIS_LY_DEFAULT = 1
AXIS_RY_DEFAULT = 4
BTN_A, BTN_Y, BTN_LB, BTN_RB, BTN_START = 0, 3, 4, 5, 7

# z 向下为正；末端坐标单位 mm
DEF_Z_MIN, DEF_Z_MAX, DEF_R_MAX = 138.0, 300.0, 150.0
DEF_HOME = (0.0, 0.0, 250.0)


def apply_deadzone_square(value, deadzone):
    """死区 + 平方曲线：|a|<dead 归零，其余按平方映射，低速段更细腻"""
    if abs(value) < deadzone:
        return 0.0
    s = (abs(value) - deadzone) / (1.0 - deadzone)
    s = max(0.0, min(1.0, s))
    return math.copysign(s * s, value)


def stick_to_velocity(lx, ly, ry, deadzone, v_xy, v_z):
    """摇杆原始值 → 末端速度 (vx, vy, vz)，单位 mm/s

    方向约定（实测）：左摇杆 右=+1 / 上=-1；右摇杆 上=-1 / 下=+1。
      x：右推 → +x
      y：上推 → +y（取反）
      z：上推 → 抬升（z 变小，取 ry 本身）
    """
    ax = apply_deadzone_square(lx, deadzone)
    ay = apply_deadzone_square(ly, deadzone)
    az = apply_deadzone_square(ry, deadzone)
    return (ax * v_xy, -ay * v_xy, az * v_z)


def clamp_to_workspace(x, y, z, z_min, z_max, r_max):
    """把目标夹到工作空间：z 范围 + xy 圆形边界（沿半径方向收）"""
    z = max(z_min, min(z_max, z))
    if r_max > 0.0:
        r = math.hypot(x, y)
        if r > r_max and r > 1e-9:
            k = r_max / r
            x *= k
            y *= k
    return x, y, z


# ---------------------------------------------------------------------------
# 可达性检查（与逆解节点同一套几何/限幅/自洽校验）
#
# 以前只按 z∈[138,300]、r≤150 夹取，但真正可达空间还受关节限幅 [-25°,70°] 约束：
#   z=180 时 r 最大约 49.5mm，z=200 时约 84.5mm……（见 README）
# 推到关节限位后继续推，手柄内部目标会继续往不可达区"积累"；回推时必须先把
# 这段欠账走完，逆解节点才开始接受新目标 → 表现就是"回推一会儿才开始动"。
# 这里每步先检查可达性，不可达就二分逼近边界、绝不把 cur 留在不可达区。
# ---------------------------------------------------------------------------
class DeltaKinematics:
    """Delta 闭式正/逆解（与 Kinematics_ik.cpp 一致，含 FK(IK) 自洽校验）。"""

    def __init__(self, d1=115.0, L1=150.0, L2=292.0, d2=40.0):
        self.d1 = float(d1)
        self.L1 = float(L1)
        self.L2 = float(L2)
        self.d2 = float(d2)

    def forward(self, theta_deg):
        """关节角(度) → 末端 (x, y, z)，z 向下为正。返回 (ok, xyz)。"""
        d1, L1, L2, d2 = self.d1, self.L1, self.L2, self.d2
        P = []
        for i in range(3):
            phi = i * 120.0 * math.pi / 180.0
            th = theta_deg[i] * math.pi / 180.0
            rr = (d1 - d2) + L1 * math.cos(th)
            P.append((rr * math.cos(phi), rr * math.sin(phi), -L1 * math.sin(th)))
        dx, dy, dz = P[1][0] - P[0][0], P[1][1] - P[0][1], P[1][2] - P[0][2]
        ex, ey, ez = P[2][0] - P[0][0], P[2][1] - P[0][1], P[2][2] - P[0][2]
        f = 0.5 * (sum(v * v for v in P[1]) - sum(v * v for v in P[0]))
        g = 0.5 * (sum(v * v for v in P[2]) - sum(v * v for v in P[0]))
        D = dx * ey - dy * ex
        if abs(D) < 1e-9:
            return False, (0.0, 0.0, 0.0)
        xa = (f * ey - g * dy) / D
        xb = (-dz * ey + ez * dy) / D
        ya = (dx * g - ex * f) / D
        yb = (-dx * ez + ex * dz) / D
        Ax, Bx = xb, xa - P[0][0]
        Ay, By = yb, ya - P[0][1]
        A = Ax * Ax + Ay * Ay + 1.0
        B = 2.0 * (Ax * Bx + Ay * By) - 2.0 * P[0][2]
        C = Bx * Bx + By * By + P[0][2] * P[0][2] - L2 * L2
        disc = B * B - 4.0 * A * C
        if disc < 0.0:
            return False, (0.0, 0.0, 0.0)
        sq = math.sqrt(disc)
        z1 = (-B + sq) / (2.0 * A)
        z2 = (-B - sq) / (2.0 * A)
        z = z1 if z1 < z2 else z2
        return True, (xa + xb * z, ya + yb * z, -z)

    def inverse(self, x, y, z_down):
        """末端 (x,y,z 向下为正) → 关节角(度)。返回 (ok, th)。"""
        d1, L1, L2, d2 = self.d1, self.L1, self.L2, self.d2
        z = -z_down
        th = [0.0, 0.0, 0.0]
        for i in range(3):
            phi = i * 120.0 * math.pi / 180.0
            c, s = math.cos(phi), math.sin(phi)
            Drad = x * c + y * s - (d1 - d2)
            Dtan = -x * s + y * c
            M = Drad * Drad + Dtan * Dtan + z * z + L1 * L1 - L2 * L2
            Rh = math.hypot(Drad, z)
            if Rh < 1e-9:
                return False, th
            val = M / (2.0 * L1 * Rh)
            if val < -1.0 or val > 1.0:
                return False, th
            th[i] = (math.atan2(-z, Drad) - math.acos(val)) * 180.0 / math.pi
        # 与节点一致：代回正解必须回到原点（0.5 mm），否则是假解
        ok, back = self.forward(th)
        if not ok:
            return False, th
        err = math.sqrt((back[0] - x) ** 2 + (back[1] - y) ** 2 + (back[2] - z_down) ** 2)
        if err > 0.5:
            return False, th
        return True, th


def check_reachable(kin, x, y, z, jmin, jmax, z_min, z_max, r_max):
    """目标是否在真正可达的工作空间内（与逆解节点守卫对齐）。

    返回 (ok, reason, theta_deg)。
    """
    if z < z_min - 1e-9 or z > z_max + 1e-9:
        return False, f"z={z:.1f} 超出 [{z_min:.0f},{z_max:.0f}]", None
    r = math.hypot(x, y)
    if r_max > 0.0 and r > r_max + 1e-9:
        return False, f"r={r:.1f} 超出 {r_max:.0f}", None
    ok, th = kin.inverse(x, y, z)
    if not ok:
        return False, "逆解不可达/假解", None
    for i in range(3):
        if th[i] < jmin[i] - 1e-6:
            return False, f"关节{i + 1} {th[i]:.2f}° < {jmin[i]:.1f}°", th
        if th[i] > jmax[i] + 1e-6:
            return False, f"关节{i + 1} {th[i]:.2f}° > {jmax[i]:.1f}°", th
    return True, None, th


def step_reachable(cur, vx, vy, vz, dt, kin, jmin, jmax, z_min, z_max, r_max):
    """沿 (vx,vy,vz) 走一步；不可达时二分逼近可达边界。

    返回 (new_xyz, blocked_reason)。blocked_reason 非 None 表示朝外走不动
    （已经在边界上），调用方保持 cur 不动即可；绝不把目标留在不可达区。
    """
    if abs(vx) < 1e-12 and abs(vy) < 1e-12 and abs(vz) < 1e-12:
        return cur, None
    first_reason = None
    for k in (1.0, 0.5, 0.25, 0.125, 0.0625, 0.03125):
        cand = [cur[0] + vx * dt * k, cur[1] + vy * dt * k, cur[2] + vz * dt * k]
        cand = list(clamp_to_workspace(cand[0], cand[1], cand[2], z_min, z_max, r_max))
        ok, reason, _ = check_reachable(
            kin, cand[0], cand[1], cand[2], jmin, jmax, z_min, z_max, r_max)
        if ok:
            return cand, None
        if first_reason is None:
            first_reason = reason
    return cur, first_reason


def selftest():
    """验证映射方向（不需要手柄、不需要 ROS）"""
    ok = True

    def chk(cond, msg):
        nonlocal ok
        print(("  [PASS] " if cond else "  [FAIL] ") + msg)
        ok = ok and cond

    dz, vxy, vz = 0.08, 30.0, 20.0
    print("映射方向自检：")
    vx, vy, zz = stick_to_velocity(1.0, 0.0, 0.0, dz, vxy, vz)
    chk(vx > 0 and abs(vy) < 1e-9, f"左摇杆右推 → +x（vx={vx:.1f}）")
    vx, vy, _ = stick_to_velocity(-1.0, 0.0, 0.0, dz, vxy, vz)
    chk(vx < 0, f"左摇杆左推 → -x（vx={vx:.1f}）")
    vx, vy, _ = stick_to_velocity(0.0, -1.0, 0.0, dz, vxy, vz)
    chk(vy > 0 and abs(vx) < 1e-9, f"左摇杆上推 → +y（vy={vy:.1f}）")
    vx, vy, _ = stick_to_velocity(0.0, 1.0, 0.0, dz, vxy, vz)
    chk(vy < 0, f"左摇杆下推 → -y（vy={vy:.1f}）")
    _, _, zz = stick_to_velocity(0.0, 0.0, -1.0, dz, vxy, vz)
    chk(zz < 0, f"右摇杆上推 → z 减小=抬升（vz={zz:.1f}）")
    _, _, zz = stick_to_velocity(0.0, 0.0, 1.0, dz, vxy, vz)
    chk(zz > 0, f"右摇杆下推 → z 增大=下探（vz={zz:.1f}）")
    vx, vy, zz = stick_to_velocity(0.01, 0.01, -0.01, dz, vxy, vz)
    chk(vx == 0 and vy == 0 and zz == 0, "死区内输出为 0")

    x, y, z = clamp_to_workspace(0, 0, 500, DEF_Z_MIN, DEF_Z_MAX, DEF_R_MAX)
    chk(z == DEF_Z_MAX, f"z 超上限被夹到 {z:.1f}")
    x, y, z = clamp_to_workspace(0, 0, 0, DEF_Z_MIN, DEF_Z_MAX, DEF_R_MAX)
    chk(z == DEF_Z_MIN, f"z 超下限被夹到 {z:.1f}")
    x, y, z = clamp_to_workspace(300, 0, 250, DEF_Z_MIN, DEF_Z_MAX, DEF_R_MAX)
    chk(abs(math.hypot(x, y) - DEF_R_MAX) < 1e-6, f"半径被夹到 {math.hypot(x, y):.1f}")

    # ---- 正/逆解（与逆解节点同一套公式）----
    print("\nDelta 正/逆解：")
    kin = DeltaKinematics(115.0, 150.0, 292.0, 40.0)
    for thv, zexp in ((-25.0, 138.512), (0.0, 186.116), (20.625, 250.0), (35.0, 300.770)):
        ok_fk, fk = kin.forward([thv, thv, thv])
        chk(ok_fk and abs(fk[2] - zexp) < 0.01 and abs(fk[0]) < 1e-6 and abs(fk[1]) < 1e-6,
            f"FK θ={thv:.3f}° → z={fk[2]:.3f}（期望 {zexp:.3f}）")
    ok_ik, th = kin.inverse(0.0, 0.0, 250.0)
    chk(ok_ik and abs(th[0] - 20.625) < 1e-3, f"IK (0,0,250) → θ={th[0]:.3f}°")
    ok_ik, th = kin.inverse(0.0, 0.0, 200.0)
    chk(ok_ik and abs(th[0] - 5.04) < 0.05, f"IK (0,0,200) → θ={th[0]:.3f}°")

    # ---- 可达性（关键：以前只夹 z/r，导致目标在不可达区积累）----
    print("\n可达性检查：")
    jmin, jmax = [-25.0] * 3, [70.0] * 3
    reach_cases = [
        ((0.0, 0.0, 250.0), True, "中心 (0,0,250)"),
        ((0.0, 150.0, 250.0), True, "z=250 r=150（可达）"),
        ((0.0, 40.0, 180.0), True, "z=180 r=40（可达）"),
        ((0.0, 100.0, 180.0), False, "z=180 r=100（关节限位，不可达）"),
        ((0.0, 150.0, 180.0), False, "z=180 r=150（不可达）"),
        ((0.0, 0.0, 138.0), False, "z=138（低于 θ=-25° 限位）"),
    ]
    for (x, y, z), expect, desc in reach_cases:
        ok_r, reason, _ = check_reachable(
            kin, x, y, z, jmin, jmax, DEF_Z_MIN, DEF_Z_MAX, DEF_R_MAX)
        chk(ok_r == expect, f"{desc}: 可达={ok_r}（{reason}）")

    # 推到边界后回推必须立刻走（不能有"欠账"）
    cur = [0.0, 0.0, 250.0]
    for _ in range(300):                      # 朝 +y 推 10 秒，撞到 r=150 边界
        cur, _ = step_reachable(cur, 0.0, 30.0, 0.0, 1.0 / 30.0,
                                kin, jmin, jmax, DEF_Z_MIN, DEF_Z_MAX, DEF_R_MAX)
    r_at_edge = math.hypot(cur[0], cur[1])
    back, _ = step_reachable(cur, 0.0, -30.0, 0.0, 1.0 / 30.0,
                             kin, jmin, jmax, DEF_Z_MIN, DEF_Z_MAX, DEF_R_MAX)
    chk(abs(r_at_edge - 150.0) < 1.0 and math.hypot(back[0], back[1]) < r_at_edge - 0.1,
        f"r=150 边界：推到 r={r_at_edge:.1f} 后回推 1 帧 → r={math.hypot(back[0], back[1]):.1f}")

    # 关键场景：z=180 沿 +x 真实可达 r≈49.6（关节限位），旧逻辑会积累到 r=150
    cur = [0.0, 0.0, 180.0]
    for _ in range(300):
        cur, _ = step_reachable(cur, 30.0, 0.0, 0.0, 1.0 / 30.0,
                                kin, jmin, jmax, DEF_Z_MIN, DEF_Z_MAX, DEF_R_MAX)
    r_joint = math.hypot(cur[0], cur[1])
    back, _ = step_reachable(cur, -30.0, 0.0, 0.0, 1.0 / 30.0,
                             kin, jmin, jmax, DEF_Z_MIN, DEF_Z_MAX, DEF_R_MAX)
    chk(40.0 < r_joint < 55.0 and math.hypot(back[0], back[1]) < r_joint - 0.1,
        f"z=180 关节限位边界：停在 r={r_joint:.1f}（旧逻辑会到 150），"
        f"回推 1 帧 → r={math.hypot(back[0], back[1]):.1f}")

    print("\n全部通过 ✓" if ok else "\n存在失败 ✗")
    return 0 if ok else 1


def main():
    if "--selftest" in sys.argv:
        return selftest()

    import rclpy
    from rclpy.node import Node
    from geometry_msgs.msg import Point

    # 手柄读取不需要窗口
    os.environ.setdefault("SDL_VIDEODRIVER", "dummy")
    os.environ.setdefault("PYGAME_HIDE_SUPPORT_PROMPT", "1")
    import pygame

    class XboxTeleop(Node):
        def __init__(self):
            super().__init__("xbox_teleop")
            gp = self.declare_parameter
            self.topic = gp("xyz_topic", "/delta_arm/target_xyz").value
            self.rate_hz = gp("rate_hz", 30.0).value
            self.v_xy = gp("max_speed_xy", 30.0).value      # mm/s
            self.v_z = gp("max_speed_z", 20.0).value        # mm/s
            self.deadzone = gp("deadzone", 0.08).value
            self.z_min = gp("z_min", DEF_Z_MIN).value
            self.z_max = gp("z_max", DEF_Z_MAX).value
            self.r_max = gp("radius_max", DEF_R_MAX).value
            # 可达性检查：几何/关节限幅必须与逆解节点（Kinematics_node）一致
            self.kin = DeltaKinematics(
                gp("d1", 115.0).value, gp("L1", 150.0).value,
                gp("L2", 292.0).value, gp("d2", 40.0).value)
            jmin = list(gp("joint_min", [-25.0, -25.0, -25.0]).value)
            jmax = list(gp("joint_max", [70.0, 70.0, 70.0]).value)
            if len(jmin) != 3 or len(jmax) != 3:
                self.get_logger().error("joint_min / joint_max 必须是 3 个数，改用 [-25, 70]")
                jmin, jmax = [-25.0] * 3, [70.0] * 3
            self.jmin = [float(v) for v in jmin]
            self.jmax = [float(v) for v in jmax]
            self.home = (gp("home_x", DEF_HOME[0]).value,
                         gp("home_y", DEF_HOME[1]).value,
                         gp("home_z", DEF_HOME[2]).value)
            self.axis_lx = gp("axis_lx", AXIS_LX_DEFAULT).value
            self.axis_ly = gp("axis_ly", AXIS_LY_DEFAULT).value
            self.axis_ry = gp("axis_ry", AXIS_RY_DEFAULT).value
            self.joy_index = gp("joy_index", 0).value
            self.dry_run = gp("dry_run", False).value
            self.fine_scale = gp("fine_scale", 0.25).value
            self.boost_scale = gp("boost_scale", 2.0).value
            if self.rate_hz < 1.0:
                self.rate_hz = 30.0

            self.pub = self.create_publisher(Point, self.topic, 10)
            self.cur = [self.home[0], self.home[1], self.home[2]]
            self.joy = None
            self.prev_btn = {}
            self.last_t = self.get_clock().now()

            pygame.init()
            pygame.joystick.init()
            self._open_joy()

            self.get_logger().info(
                f"发布 {self.topic} @ {self.rate_hz:.0f} Hz | 左摇杆→xy "
                f"({self.v_xy:.0f} mm/s) | 右摇杆上下→z ({self.v_z:.0f} mm/s)")
            self.get_logger().info(
                f"工作空间: z∈[{self.z_min:.0f}, {self.z_max:.0f}] mm, r≤{self.r_max:.0f} mm | "
                f"home=({self.home[0]:.1f}, {self.home[1]:.1f}, {self.home[2]:.1f})"
                + ("  [dry-run]" if self.dry_run else ""))
            self.get_logger().info(
                f"可达性检查: d1={self.kin.d1:.0f} L1={self.kin.L1:.0f} "
                f"L2={self.kin.L2:.0f} d2={self.kin.d2:.0f} mm, "
                f"关节限幅 [{self.jmin[0]:.0f},{self.jmax[0]:.0f}]°（需与逆解节点一致）")
            ok_home, why_home, _ = check_reachable(
                self.kin, self.home[0], self.home[1], self.home[2],
                self.jmin, self.jmax, self.z_min, self.z_max, self.r_max)
            if not ok_home:
                self.get_logger().warn(f"home 目标不可达（{why_home}），请检查几何/限幅参数")
            self.create_timer(1.0 / self.rate_hz, self.on_tick)

        # ---------- 手柄 ----------
        def _open_joy(self):
            n = pygame.joystick.get_count()
            if n == 0:
                self.joy = None
                return
            idx = min(self.joy_index, n - 1)
            j = pygame.joystick.Joystick(idx)
            j.init()
            self.joy = j
            self.get_logger().info(
                f"手柄 {idx + 1}/{n}: {j.get_name()}  轴={j.get_numaxes()} 键={j.get_numbuttons()} "
                f"hat={j.get_numhats()}")

        def _btn(self, i):
            if self.joy is None or i >= self.joy.get_numbuttons():
                return False
            return bool(self.joy.get_button(i))

        def _edge(self, i):
            """按键按下的那一刻返回 True（避免长按重复触发）"""
            now = self._btn(i)
            was = self.prev_btn.get(i, False)
            self.prev_btn[i] = now
            return now and not was

        # ---------- 定时器 ----------
        def on_tick(self):
            now = self.get_clock().now()
            dt = (now - self.last_t).nanoseconds * 1e-9
            self.last_t = now
            if dt <= 0.0 or dt > 0.5:
                dt = 1.0 / self.rate_hz

            if self.joy is None:
                self._open_joy()
                if self.joy is None:
                    self.get_logger().warn(
                        "没有检测到手柄（pygame 0 个）——保持当前目标不动；"
                        "检查 /dev/input 权限或 usb 连接", throttle_duration_sec=5.0)
                    self._publish()
                    return

            pygame.event.pump()
            for e in pygame.event.get():
                if e.type == pygame.JOYDEVICEREMOVED:
                    self.get_logger().warn("手柄被拔出，保持当前目标")
                    self.joy = None

            if self.joy is None:
                self._publish()
                return

            # 按键
            if self._edge(BTN_A):
                self.cur = [self.home[0], self.home[1], self.home[2]]
                self.get_logger().info(
                    f"A: 回 home ({self.cur[0]:.1f}, {self.cur[1]:.1f}, {self.cur[2]:.1f})")
            if self._edge(BTN_Y):
                self.get_logger().info(
                    f"Y: 当前目标 ({self.cur[0]:.2f}, {self.cur[1]:.2f}, {self.cur[2]:.2f})")
            if self._edge(BTN_START):
                self.get_logger().warn("START: 退出节点（目标保持在最后一次值）")
                rclpy.shutdown()
                return

            # 速度档位
            scale = 1.0
            if self._btn(BTN_LB):
                scale *= self.fine_scale
            if self._btn(BTN_RB):
                scale *= self.boost_scale

            lx = self.joy.get_axis(self.axis_lx) if self.joy.get_numaxes() > self.axis_lx else 0.0
            ly = self.joy.get_axis(self.axis_ly) if self.joy.get_numaxes() > self.axis_ly else 0.0
            ry = self.joy.get_axis(self.axis_ry) if self.joy.get_numaxes() > self.axis_ry else 0.0

            vx, vy, vz = stick_to_velocity(lx, ly, ry, self.deadzone, self.v_xy, self.v_z)
            if scale != 1.0:
                vx, vy, vz = vx * scale, vy * scale, vz * scale

            # 积分 + 可达性检查：不可达时二分逼近边界，绝不把 cur 留在不可达区
            # （以前只夹 z/r，目标会在关节限位外的“不可达区”积累，回推要先把欠账走完）
            new_cur, blocked = step_reachable(
                self.cur, vx, vy, vz, dt, self.kin, self.jmin, self.jmax,
                self.z_min, self.z_max, self.r_max)
            if blocked is not None:
                self.get_logger().warn(
                    f"已到可达空间边界（{blocked}），目标停住；往回推即可",
                    throttle_duration_sec=1.0)
            self.cur = new_cur

            if self.dry_run:
                self.get_logger().info(
                    f"[dry-run] stick=({lx:+.2f},{ly:+.2f},{ry:+.2f}) "
                    f"v=({vx:+.1f},{vy:+.1f},{vz:+.1f}) "
                    f"→ xyz=({self.cur[0]:.2f}, {self.cur[1]:.2f}, {self.cur[2]:.2f})"
                    + (f"  [blocked: {blocked}]" if blocked else ""),
                    throttle_duration_sec=0.5)
                return
            self._publish()

        def _publish(self):
            msg = Point()
            msg.x, msg.y, msg.z = self.cur[0], self.cur[1], self.cur[2]
            self.pub.publish(msg)

    rclpy.init()
    node = XboxTeleop()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
        pygame.quit()
    return 0


if __name__ == "__main__":
    sys.exit(main())
