"""Your code for the AV branch: fill in every ``# BEGIN TODO n`` ... ``# END TODO n`` block.

The names and signatures of ``astar``, ``quintic_lane_change``, ``pid_step``, ``pure_pursuit``, ``stanley``,
``mpc_step`` and ``Controller`` are the same as in ``avsim/stubs.py`` (see ``avsim/docs`` in the AV-SIM repo).
Units: metres, seconds, radians. Angles counter-clockwise, ``yaw = 0`` along +x.

TODO 1  bicycle_step, turning_radius          kinematics
TODO 2  astar, plan_parking                   grid planning (parking lot)
TODO 3  quintic_lane_change, min_duration     trajectory for a lane change
TODO 4  pid_step                              speed control
TODO 5  pure_pursuit, stanley                 steering laws
TODO 6  LaneKeeper                            closed loop in one lane
TODO 7  Controller                            full highway driver (lane changes + traffic)
Bonus   mpc_step, safety_filter
"""
from __future__ import annotations

import heapq
import math

import numpy as np

from .scaffold import DriverScaffold, curve_speed

__all__ = ["bicycle_step", "turning_radius", "astar", "inflate", "plan_parking", "quintic_lane_change",
           "min_duration", "resample", "fillet", "pid_step", "pure_pursuit", "stanley", "LaneKeeper", "Controller", "mpc_step",
           "safety_filter", "WHEELBASE", "MAX_STEER"]

WHEELBASE = 2.8   # m, same car as avsim.vehicle.CAR
MAX_STEER = 0.55  # rad


def _wrap(a):
    return (a + math.pi) % (2 * math.pi) - math.pi


# ============================================================================ TODO 1 · kinematics
def bicycle_step(state, steer: float, accel: float, dt: float = 0.05, wheelbase: float = WHEELBASE):
    """One Euler step of the kinematic bicycle, reference point at the centre of the car (``lr = L / 2``).

    ``beta = atan(lr / L * tan(steer))``; ``x += v cos(yaw + beta) dt``; ``y += v sin(yaw + beta) dt``;
    ``yaw += v / lr * sin(beta) dt``; ``v = max(0, v + accel dt)``. (The engine ``avsim.vehicle.step_bicycle``
    uses the midpoint of ``v`` and ``yaw`` instead, so after 5 s the two differ by ~0.2 m: integration error.)

    Args:
        state: ``[x, y, yaw, v]``.
        steer: Front-wheel angle (rad), already within limits.
        accel: Acceleration (m/s^2).

    Returns:
        New ``np.array([x, y, yaw, v])``.
    """
    # BEGIN TODO 1
    x, y, yaw, v = (float(q) for q in state[:4])
    lr = wheelbase / 2.0                                   # điểm tham chiếu ở giữa xe
    beta = math.atan(lr / wheelbase * math.tan(steer))     # góc trượt: hướng vận tốc lệch khỏi thân xe
    x += v * math.cos(yaw + beta) * dt
    y += v * math.sin(yaw + beta) * dt
    yaw += v / lr * math.sin(beta) * dt                    # tốc độ quay thân xe
    v = max(0.0, v + accel * dt)                           # xe không chạy lùi
    return np.array([x, y, yaw, v])
    # END TODO 1


def turning_radius(steer: float, wheelbase: float = WHEELBASE) -> float:
    """Radius (m) of the circle driven by the rear axle at a constant steering angle: ``L / tan(steer)``.

    Returns ``inf`` for ``steer == 0``; the sign follows the steering (positive = left).
    """
    # BEGIN TODO 1
    t = math.tan(steer)
    if abs(t) < 1e-12:
        return math.inf                                    # bánh thẳng: đi thẳng, bán kính vô hạn
    return wheelbase / t                                   # dấu theo tan: rẽ trái dương
    # END TODO 1


# ============================================================================ TODO 2 · grid planning
def inflate(grid, radius_cells: int):
    """Grow obstacles by ``radius_cells`` (disc kernel) so the car can be planned as a point. Given."""
    g = np.asarray(grid, bool)
    out = g.copy()
    r = int(radius_cells)
    H, W = g.shape
    for dr in range(-r, r + 1):
        for dc in range(-r, r + 1):
            if dr * dr + dc * dc > r * r + 0.5 or (dr == 0 and dc == 0):
                continue
            src = g[max(0, -dr):H - max(0, dr), max(0, -dc):W - max(0, dc)]
            out[max(0, dr):H - max(0, -dr), max(0, dc):W - max(0, -dc)] |= src
    return out


def astar(blocked, start, goal):
    """A* between two ``(row, col)`` cells of a boolean grid (``True`` = blocked).

    8-connected moves (cost 1 straight, sqrt(2) diagonal), Euclidean heuristic, and no corner cutting:
    a diagonal move is forbidden when either of the two cells it passes between is blocked.

    Returns:
        List of ``(row, col)`` from start to goal (both included), or ``None`` if unreachable.
    """
    # BEGIN TODO 2
    g = np.asarray(blocked, bool)
    H, W = g.shape
    start, goal = (int(start[0]), int(start[1])), (int(goal[0]), int(goal[1]))

    def bad(c):                                            # ngoài lưới hoặc bị chặn
        return not (0 <= c[0] < H and 0 <= c[1] < W) or g[c]

    if bad(start) or bad(goal):
        return None

    def h(c):                                              # heuristic Euclid: không vượt chi phí thật
        return math.hypot(c[0] - goal[0], c[1] - goal[1])

    moves = [(dr, dc, math.hypot(dr, dc)) for dr in (-1, 0, 1) for dc in (-1, 0, 1) if dr or dc]
    gcost, parent, closed = {start: 0.0}, {start: None}, set()
    heap, tie = [(h(start), 0, start)], 0
    while heap:
        _, _, cur = heapq.heappop(heap)
        if cur in closed:                                  # bản ghi cũ, đã có đường rẻ hơn
            continue
        if cur == goal:
            path = []
            while cur is not None:
                path.append(cur)
                cur = parent[cur]
            return path[::-1]
        closed.add(cur)
        for dr, dc, cost in moves:
            nb = (cur[0] + dr, cur[1] + dc)
            if bad(nb) or nb in closed:
                continue
            if dr and dc and (bad((cur[0], cur[1] + dc)) or bad((cur[0] + dr, cur[1]))):
                continue                                   # không cắt góc qua ô bị chặn
            ng = gcost[cur] + cost
            if ng < gcost.get(nb, math.inf):
                gcost[nb], parent[nb] = ng, cur
                tie += 1
                heapq.heappush(heap, (ng + h(nb), tie, nb))
    return None
    # END TODO 2


def plan_parking(env, margin_cells: int = 1, margin: float = 0.3, radius: float = 3.0, spacing: float = 0.25):
    """Path from ``env.start`` to ``env.goal`` in a ``parking_aa`` scenario.

    Steps: inflate the grid by ``margin_cells + 1`` (fall back to thinner margins if no path), free the
    start and goal cells, run ``astar``, convert cells to their centres in metres, pin the first and last
    point to the exact start and goal, then remove waypoints while the straight shortcut stays clear
    (every 0.25 m the car footprint ``env.pose_free(x, y, heading)`` is free, also shifted ``margin`` m to
    either side),
    round every corner with the given ``fillet`` (arc of ``radius`` m, so curvature <= 1/radius where the
    arc fits; ``env.check_path`` wants <= 0.40 1/m) and resample every ``spacing`` metres: the built-in follower looks for the NEAREST waypoint, so a
    sparse path cannot be followed.

    Returns:
        ``(n, 2)`` array of ``[x, y]`` (m), or ``None``.
    """
    # BEGIN TODO 2
    cell = env.cell
    sx, sy = float(env.start[0]), float(env.start[1])
    gx, gy = float(env.goal[0]), float(env.goal[1])
    gh = float(env.goal[2])
    s_cell, g_cell = env.cell_of(sx, sy), env.cell_of(gx, gy)
    cells, grid, approach = None, None, None
    for m in range(margin_cells + 1, -1, -1):              # biên dày trước, không có đường thì mỏng dần
        grid = inflate(env.grid, m)
        grid[s_cell] = grid[g_cell] = False                # ô xuất phát và ô đích luôn trống
        # Điểm tiếp cận: lùi khỏi đích ngược hướng đỗ 6 m (rồi 5, 4, 3 m) cho chặng cuối là đoạn thẳng,
        # xe dài 4,6 m quay tối thiểu R = 4,57 m nên cần chỗ để nắn thẳng trước khi vào ô đỗ.
        for back in (6.0, 5.0, 4.0, 3.0):
            ax, ay = gx - back * math.cos(gh), gy - back * math.sin(gh)
            a_cell = env.cell_of(ax, ay)
            if (0 <= a_cell[0] < grid.shape[0] and 0 <= a_cell[1] < grid.shape[1] and not grid[a_cell]
                    and all(env.pose_free(gx - u * math.cos(gh), gy - u * math.sin(gh), gh)
                            for u in np.arange(0.0, back + 1e-9, 0.25))):
                cells = astar(grid, s_cell, a_cell)
                if cells is not None:
                    approach = (ax, ay)
                    break
        if cells is None:                                  # không có điểm tiếp cận dùng được: đi thẳng tới đích
            cells = astar(grid, s_cell, g_cell)
        if cells is not None:
            break
    if cells is None:
        return None
    # Ô (hàng = y, cột = x) -> tâm ô theo mét; ghim hai đầu vào đúng điểm xuất phát và điểm cuối.
    pts = np.array([[(c + 0.5) * cell, (r + 0.5) * cell] for r, c in cells])
    pts[0] = (sx, sy)
    pts[-1] = approach if approach is not None else (gx, gy)

    def centre_ok(x, y):
        """Tâm xe nằm trong ô trống của lưới ĐÃ LÀM PHỒNG (giữ biên mà A* đã đảm bảo)."""
        r, c = env.cell_of(x, y)
        return 0 <= r < grid.shape[0] and 0 <= c < grid.shape[1] and not grid[r, c]

    def free(x, y, head):                                  # dùng cho cả cắt tắt lẫn bo góc
        return centre_ok(x, y) and env.pose_free(x, y, head)

    def clear(a, b):
        """Đoạn a -> b đi được: mỗi 0,25 m, tâm ở ô trống của lưới làm phồng và khung xe (hướng theo đoạn)
        trống, kể cả khi lệch ``margin`` sang hai bên."""
        dx, dy = b[0] - a[0], b[1] - a[1]
        length = math.hypot(dx, dy)
        head = math.atan2(dy, dx)
        nx, ny = -math.sin(head), math.cos(head)           # pháp tuyến trái của đoạn
        for u in np.linspace(0.0, 1.0, max(2, int(math.ceil(length / 0.25)) + 1)):
            x, y = a[0] + dx * u, a[1] + dy * u
            if not centre_ok(x, y):
                return False
            for off in (0.0, margin, -margin):
                if not env.pose_free(x + nx * off, y + ny * off, head):
                    return False
        return True

    # Bỏ điểm thừa: từ điểm i, nhảy tới điểm xa nhất j mà đoạn i -> j còn trống (luôn giữ được i + 1).
    keep, i = [pts[0]], 0
    while i < len(pts) - 1:
        j = len(pts) - 1
        while j > i + 1 and not clear(pts[i], pts[j]):
            j -= 1
        keep.append(pts[j])
        i = j
    if approach is not None:
        keep.append(np.array([gx, gy]))                    # chặng cuối thẳng: điểm tiếp cận -> đích
    path = fillet(np.array(keep), radius, free)            # bo góc bằng cung tròn bán kính `radius`
    return resample(path, spacing)                         # điểm dày: bộ bám đường tìm điểm GẦN NHẤT
    # END TODO 2


def fillet(path, radius: float, free, step: float = 0.25):
    """Replace each corner of a polyline by a circular arc tangent to both legs. Given.

    The arc radius is ``radius``, smaller if a leg is too short (an arc may use at most half of a middle
    leg and all but 0.5 m of a first or last leg) or if ``free(x, y, heading)`` fails on the arc; a corner
    whose radius drops under 1 m is kept sharp.
    """
    p = np.asarray(path, float)
    if len(p) < 3:
        return p
    out = [p[0]]
    for i in range(1, len(p) - 1):
        a, c, b = p[i - 1], p[i], p[i + 1]
        l1, l2 = np.hypot(*(c - a)), np.hypot(*(b - c))
        u1, u2 = (c - a) / l1, (b - c) / l2
        cross = u1[0] * u2[1] - u1[1] * u2[0]
        theta = math.atan2(abs(cross), float(u1 @ u2))  # turning angle
        if theta < 1e-3:
            out.append(c)
            continue
        cap1 = l1 - 0.5 if i == 1 else 0.5 * l1
        cap2 = l2 - 0.5 if i == len(p) - 2 else 0.5 * l2
        r = min(radius, max(min(cap1, cap2), 0.0) / math.tan(theta / 2))
        arc = None
        while r >= 1.0:
            t = r * math.tan(theta / 2)
            start = c - u1 * t
            normal = np.array([-u1[1], u1[0]]) * math.copysign(1.0, cross)
            centre = start + normal * r
            n = max(2, int(math.ceil(r * theta / step)))
            phi0 = math.atan2(*(start - centre)[::-1])
            phis = phi0 + math.copysign(1.0, cross) * theta * np.arange(n + 1) / n
            cand = centre + r * np.stack([np.cos(phis), np.sin(phis)], axis=1)
            heads = phis + math.copysign(math.pi / 2, cross)
            if all(free(q[0], q[1], h) for q, h in zip(cand, heads)):
                arc = cand
                break
            r *= 0.7
        out.extend(arc if arc is not None else [c])
    out.append(p[-1])
    return np.array(out)




def resample(path, spacing: float = 0.25):
    """Points every ``spacing`` metres along a polyline (first and last point kept). Given."""
    p = np.asarray(path, float)
    cum = np.concatenate([[0.0], np.cumsum(np.hypot(*np.diff(p, axis=0).T))])
    if cum[-1] < 1e-9:
        return p[:1].copy()
    s = np.append(np.arange(0.0, cum[-1], spacing), cum[-1])
    return np.stack([np.interp(s, cum, p[:, 0]), np.interp(s, cum, p[:, 1])], axis=1)


# ============================================================================ TODO 3 · lane change
def quintic_lane_change(road, s0: float, d0: float, d_dot0: float, d1: float, v: float, T: float, dt: float = 0.1):
    """Lateral quintic ``d(t) = sum c_i t^i`` from ``d0`` to ``d1`` in ``T`` seconds at constant speed ``v``.

    Boundary conditions: ``d(0) = d0``, ``d'(0) = d_dot0``, ``d''(0) = 0``, ``d(T) = d1``, ``d'(T) = d''(T) = 0``.
    Sample ``t = 0, dt, ..., T``; ``s = s0 + v t``; ``xy`` from ``road.to_xy(s, d)``.

    Returns:
        dict ``t, s, d, xy (n, 2), jerk_cost`` (``sum(d'''(t)^2) * dt``) and ``coeffs`` (6,), lowest order first.
    """
    # BEGIN TODO 3
    # Ba điều kiện đầu cho ngay c0, c1, c2; ba điều kiện cuối là hệ tuyến tính 3x3 cho c3, c4, c5.
    c0, c1, c2 = float(d0), float(d_dot0), 0.0
    A = np.array([[T ** 3, T ** 4, T ** 5],
                  [3 * T ** 2, 4 * T ** 3, 5 * T ** 4],
                  [6 * T, 12 * T ** 2, 20 * T ** 3]])
    rhs = np.array([d1 - c0 - c1 * T,                      # d(T) = d1
                    -c1,                                   # d'(T) = 0
                    0.0])                                  # d''(T) = 0
    c3, c4, c5 = np.linalg.solve(A, rhs)
    coeffs = np.array([c0, c1, c2, c3, c4, c5])
    n = max(1, int(round(T / dt)))
    t = np.linspace(0.0, T, n + 1)                         # t = 0, dt, ..., T (điểm cuối đúng bằng T)
    d = np.polyval(coeffs[::-1], t)
    jerk = 6 * c3 + 24 * c4 * t + 60 * c5 * t ** 2         # d'''(t)
    s = s0 + v * t
    x, y, _ = road.to_xy(s, d)
    return {"t": t, "s": s, "d": d, "xy": np.stack([np.asarray(x, float), np.asarray(y, float)], axis=1),
            "jerk_cost": float(np.sum(jerk ** 2) * dt), "coeffs": coeffs}
    # END TODO 3


def min_duration(D: float, a_lat_max: float = 2.0, j_lat_max: float = 4.0) -> float:
    """Shortest ``T`` (s) for a rest-to-rest quintic of lateral size ``|D|`` (m) that respects both limits.

    For that quintic the peak lateral acceleration is ``10 / sqrt(3) * D / T^2`` and the peak jerk is
    ``60 * D / T^3`` (derive them: maxima of ``d''`` and ``d'''``).
    """
    # BEGIN TODO 3
    D = abs(float(D))
    t_acc = math.sqrt(10.0 / math.sqrt(3.0) * D / a_lat_max)    # 10/sqrt(3) D / T^2 <= a_lat_max
    t_jerk = (60.0 * D / j_lat_max) ** (1.0 / 3.0)               # 60 D / T^3 <= j_lat_max
    return max(t_acc, t_jerk)                                    # phải thoả cả hai: lấy T lớn hơn
    # END TODO 3


# ============================================================================ TODO 4 · PID
def pid_step(state, err: float, dt: float, kp: float, ki: float = 0.0, kd: float = 0.0,
             limit: float = float("inf"), i_limit: float = float("inf")):
    """One PID step without hidden state; ``state = (integral, previous_error)``, start with ``(0.0, None)``.

    ``integral`` is clamped to ``[-i_limit, i_limit]`` (anti wind-up); the derivative is 0 on the first call;
    ``u = kp e + ki integral + kd de/dt`` is clipped to ``[-limit, limit]``.

    Returns:
        ``(u, (integral, err))``.
    """
    # BEGIN TODO 4
    integral, prev = state
    integral = min(i_limit, max(-i_limit, integral + err * dt))    # chống bão hoà tích phân: kẹp tích phân
    deriv = 0.0 if prev is None else (err - prev) / dt            # bước đầu không có đạo hàm (không "giật")
    u = kp * err + ki * integral + kd * deriv
    u = min(limit, max(-limit, u))                                # kẹp đầu ra
    return u, (integral, err)
    # END TODO 4


# ============================================================================ TODO 5 · steering laws
def pure_pursuit(pose, target, wheelbase: float = WHEELBASE) -> float:
    """Steering (rad) that puts a bicycle at ``pose = (x, y, yaw)`` on a circle through ``target = (x, y)``.

    With ``(lx, ly)`` the target in the car frame and ``l^2 = lx^2 + ly^2``: ``atan2(2 L ly, l^2)`` (0 if ``l^2 < 1e-6``).
    """
    # BEGIN TODO 5
    x, y, yaw = (float(q) for q in pose[:3])
    dx, dy = float(target[0]) - x, float(target[1]) - y
    lx = math.cos(yaw) * dx + math.sin(yaw) * dy           # điểm đích trong hệ xe: lx phía trước
    ly = -math.sin(yaw) * dx + math.cos(yaw) * dy          # ly sang trái
    l2 = lx * lx + ly * ly
    if l2 < 1e-6:
        return 0.0
    return math.atan2(2.0 * wheelbase * ly, l2)            # = atan(2 L sin(alpha) / l)
    # END TODO 5


def stanley(pose, v: float, path_xy, path_yaw, k: float = 1.2, k_soft: float = 1.0, wheelbase: float = WHEELBASE) -> float:
    """Stanley steering (rad) measured at the front axle (``pose`` is the car centre, front = centre + L/2).

    Nearest path point ``p`` to the front axle; cross-track error ``e`` positive when the axle is LEFT of the path;
    return ``wrap(path_yaw[p] - yaw) + atan2(-k e, v + k_soft)``.
    """
    # BEGIN TODO 5
    x, y, yaw = (float(q) for q in pose[:3])
    fx = x + 0.5 * wheelbase * math.cos(yaw)               # trục trước = tâm xe + L/2 theo hướng xe
    fy = y + 0.5 * wheelbase * math.sin(yaw)
    pts = np.asarray(path_xy, float)
    p = int(np.argmin((pts[:, 0] - fx) ** 2 + (pts[:, 1] - fy) ** 2))   # điểm đường gần trục trước nhất
    py = float(path_yaw[p])
    rx, ry = fx - pts[p, 0], fy - pts[p, 1]
    e = math.cos(py) * ry - math.sin(py) * rx              # tích có hướng tiếp tuyến x (trục trước - p): > 0 khi lệch trái
    return _wrap(py - yaw) + math.atan2(-k * e, v + k_soft)
    # END TODO 5


# ============================================================================ TODO 6 · lane keeper
class LaneKeeper:
    """Keeps the lane the car starts in at ``v_set`` (curve speed limit applied), no lane changes.

    Args:
        road: ``avsim.road.Road``.
        v_set: Cruise speed (m/s).
        law: ``'stanley'`` or ``'pure_pursuit'``.
        k: Stanley gain.
        ld_gain: Pure-pursuit look-ahead ``max(ld_min, ld_gain * v)`` (m).
        ld_min: Minimum look-ahead (m).
        ff: Add curvature feed-forward ``atan(L * kappa)`` to Stanley.
        kp_v, ki_v: PI gains of the speed loop (``pid_step``).

    ``LaneKeeper(...)(obs) -> (steer, accel)``.
    """

    def __init__(self, road, v_set: float = 23.0, law: str = "stanley", k: float = 1.2, ld_gain: float = 0.5,
                 ld_min: float = 4.0, ff: bool = True, kp_v: float = 0.6, ki_v: float = 0.05):
        if law not in ("stanley", "pure_pursuit"):
            raise ValueError("law must be 'stanley' or 'pure_pursuit'")
        self.road, self.v_set, self.law, self.k = road, v_set, law, k
        self.ld_gain, self.ld_min, self.ff, self.kp_v, self.ki_v = ld_gain, ld_min, ff, kp_v, ki_v
        self.lane_d = None
        self.pid = (0.0, None)

    def __call__(self, obs):
        # BEGIN TODO 6
        x, y, yaw, v = (float(q) for q in obs["ego"][:4])
        s = float(obs["frenet"][0])
        if self.lane_d is None:                            # nhớ làn xuất phát, giữ nó suốt lượt chạy
            self.lane_d = float(obs["lane"]["d_centers"][obs["lane"]["index"]])
        if self.law == "pure_pursuit":
            ld = max(self.ld_min, self.ld_gain * v)        # khoảng nhìn trước tăng theo tốc độ
            tx, ty, _ = self.road.to_xy(s + ld, self.lane_d)
            steer = pure_pursuit((x, y, yaw), (float(tx), float(ty)))
        else:
            ss = s + np.arange(-5.0, 30.0, 0.5)            # đoạn tâm làn quanh xe, đủ phủ trục trước
            px, py, pyaw = self.road.to_xy(ss, self.lane_d)
            steer = stanley((x, y, yaw), v, np.stack([px, py], axis=1), pyaw, k=self.k)
            if self.ff:                                    # feed-forward: góc lái để đi đúng độ cong của đường
                kappa = float(self.road.curvature_at(s + 0.5 * WHEELBASE))
                steer += math.atan(WHEELBASE * kappa)
        steer = max(-MAX_STEER, min(MAX_STEER, steer))
        v_ref = curve_speed(self.road, s, self.v_set)      # giảm tốc trước khúc cua
        accel, self.pid = pid_step(self.pid, v_ref - v, 0.05, self.kp_v, self.ki_v, limit=3.0, i_limit=10.0)
        return steer, accel
        # END TODO 6


# ============================================================================ TODO 7 · full driver
class Controller(DriverScaffold):
    """Driver for ``drive_course``: ``Controller(road)(obs) -> (steer_rad, accel_mps2, extras)``.

    Given by the scaffold: ``perceive``, ``lead_gap``, ``lane_is_safe``, ``blocked_ahead``, ``speed_command``.
    You write the behaviour: when to change lane (a slower car blocks us and the target lane is safe; go back
    right when the right lane is free), the lateral plan (``quintic_lane_change`` with ``T = max(t_lc,
    min_duration(...))``) and the tracking (Stanley on the planned ``d`` + curvature feed-forward).
    """

    def __init__(self, road, v_set: float = 23.0, t_lc: float = 4.5, k_lat: float = 1.5, k_soft: float = 2.0,
                 **scaffold_kw):
        super().__init__(road, v_set, t_lc, **scaffold_kw)   # e.g. j_brake, j_up
        self.k_lat, self.k_soft = k_lat, k_soft
        self.plan = None       # dict from quintic_lane_change while a lane change is running
        self.target = None     # lane index we are driving in / towards
        self.accel = 0.0
        self.cooldown = 0.0    # seconds before another lane change may start

    def _d_ref(self, t, lane_d):
        """Lateral reference (m) at time ``t``: the running quintic, else the target lane centre (no side effects)."""
        # BEGIN TODO 7
        p = self.plan
        if p is None:
            return float(lane_d)                           # không đổi làn: bám tâm làn đích
        tau = float(t) - p["t0"]                           # thời gian tính từ lúc bắt đầu đổi làn
        if tau >= p["t"][-1]:
            return float(p["d"][-1])                       # đã xong quỹ đạo: đứng ở làn mới
        return float(np.interp(max(tau, 0.0), p["t"], p["d"]))
        # END TODO 7

    def _decide(self, obs, s, d, v, acts):
        """Pick the target lane; start a quintic plan when it changes."""
        # BEGIN TODO 7
        if self.plan is not None or self.cooldown > 0:     # đang đổi làn hoặc vừa đổi xong: giữ nguyên
            return
        road, cur = self.road, self.target
        new = None
        if self.blocked_ahead(float(road.lane_d(cur)), s, v, acts):
            # Xe chậm chắn trước: thử vượt bên trái trước, rồi bên phải; làn đích phải an toàn và không bị chắn.
            for lane in (cur + 1, cur - 1):
                if (0 <= lane < road.lanes and self.lane_is_safe(lane, s, d, v, acts)
                        and not self.blocked_ahead(float(road.lane_d(lane)), s, v, acts)):
                    new = lane
                    break
        elif cur > 0:
            # Giữ phải: làn bên phải an toàn và phía trước trống ít nhất 80 m thì về làn phải.
            right = cur - 1
            lead = self.lead_gap(float(road.lane_d(right)), s, acts)
            if (lead is None or lead[0] > 80.0) and self.lane_is_safe(right, s, d, v, acts):
                new = right
        if new is None:
            return
        d1 = float(road.lane_d(new))
        d_dot0 = v * math.sin(float(obs["frenet"][2]))     # tốc độ ngang hiện tại (m/s)
        T = max(self.t_lc, min_duration(d1 - d))           # đủ lâu để gia tốc ngang và jerk ngang trong giới hạn
        plan = quintic_lane_change(road, s, d, d_dot0, d1, max(v, 1.0), T, dt=0.05)
        plan["t0"] = float(obs["t"])
        self.plan, self.target = plan, new
        self.cooldown = T + 1.0                            # chờ thêm 1 s sau khi đổi xong mới được đổi tiếp
        # END TODO 7

    def __call__(self, obs):
        # BEGIN TODO 7
        dt = 0.05
        t = float(obs["t"])
        x, y, yaw, v = (float(q) for q in obs["ego"][:4])
        s, d = float(obs["frenet"][0]), float(obs["frenet"][1])
        road = self.road
        acts = self.perceive(obs)                          # xe khác trong hệ Frenet (có nhớ khi bị mất dấu)
        if self.target is None:
            self.target = int(road.lane_index(d))          # làn xuất phát
        self.cooldown = max(0.0, self.cooldown - dt)
        if self.plan is not None and t - self.plan["t0"] >= self.plan["t"][-1]:
            self.plan = None                               # quỹ đạo đổi làn đã chạy xong
        self._decide(obs, s, d, v, acts)
        lane_d = float(road.lane_d(self.target))
        # Tốc độ: ACC theo xe trước ở làn hiện tại và làn đích, giới hạn tốc độ vào cua, giới hạn jerk (scaffold).
        lanes_d = sorted({float(road.lane_d(road.lane_index(d))), lane_d})
        self.accel = self.speed_command(s, d, v, lanes_d, acts, self.accel, dt)
        # Đường tham chiếu ngang: d_ref theo quãng đường phía trước, đổi s -> thời gian bằng tốc độ hiện tại.
        ss = s + np.arange(-5.0, 30.0, 0.5)
        if self.plan is not None:
            p = self.plan
            ts = p["t0"] + (ss - p["s"][0]) / max(v, 1.0)
            dd = np.array([self._d_ref(tt, lane_d) for tt in ts])
        else:
            dd = np.full_like(ss, lane_d)
        px, py, pyaw = road.to_xy(ss, dd)
        # Hướng đường tham chiếu = hướng đường + góc do d thay đổi theo s.
        pyaw = np.asarray(pyaw, float) + np.arctan(np.gradient(dd, ss))
        steer = stanley((x, y, yaw), v, np.stack([px, py], axis=1), pyaw, k=self.k_lat, k_soft=self.k_soft)
        steer += math.atan(WHEELBASE * float(road.curvature_at(s + 0.5 * WHEELBASE)))   # feed-forward độ cong
        steer = max(-MAX_STEER, min(MAX_STEER, steer))
        extras = {"plan": np.stack([px, py], axis=1),
                  "hud": {"target_lane": int(self.target), "d_ref": round(self._d_ref(t, lane_d), 2)}}
        return steer, self.accel, extras
        # END TODO 7


# ============================================================================ Bonus · MPC and safety filter
def mpc_step(e_y: float, e_psi: float, v, kappa, steer_prev: float = 0.0, ref=0.0, horizon: int = 15, dt: float = 0.1,
             q_y: float = 2.0, q_psi: float = 0.5, r: float = 0.5, r_rate: float = 2.0, wheelbase: float = WHEELBASE,
             max_steer: float = MAX_STEER, max_rate: float = 1.2, iters: int = 60, warm=None):
    """Lateral MPC on ``e_y += v dt e_psi``, ``e_psi += (v dt / L) u - v kappa dt`` (same signature as ``avsim.stubs``).

    The predicted errors are linear in ``u``, so the cost is a quadratic ``0.5 u^T H u + g^T u + c``. Solve it by
    projected gradient (step ``1 / lambda_max(H)``), projecting after every step onto ``|u| <= max_steer`` and the
    rate limit (clip each ``u[k]`` to ``u[k-1] +- max_rate dt`` in order).

    Returns:
        ``(steer, info)`` with ``info = {"u": (N,), "e_y": (N+1,), "e_psi": (N+1,), "cost": float}``.
    """
    # BEGIN BONUS
    raise NotImplementedError("bonus chưa làm")
    # END BONUS


def safety_filter(steer: float, accel: float, v: float, gap=None, v_lead: float = 0.0, a_lat_max: float = 3.0,
                  ttc_min: float = 3.0, d0: float = 5.0, a_brake: float = -6.0, wheelbase: float = WHEELBASE):
    """Last layer before the actuators: change the command only when it is unsafe.

    1. Lateral: the bicycle at speed ``v`` and steering ``delta`` has ``a_lat = v^2 tan(delta) / L``; clamp
       ``|delta| <= atan(a_lat_max L / v^2)``.
    2. Longitudinal: with a car ahead (``gap`` m, closing speed ``v - v_lead > 0``) and time to collision
       ``gap / (v - v_lead) < ttc_min``, command at most the deceleration that stops the closing before
       ``d0``: ``-(v - v_lead)^2 / (2 max(gap - d0, 0.5))`` (and never weaker than the planner's command).

    Returns:
        ``(steer, accel, info)`` with ``info = {"lat_clamped": bool, "ttc": float, "brake": bool}``.
    """
    # BEGIN BONUS
    raise NotImplementedError("bonus chưa làm")
    # END BONUS
