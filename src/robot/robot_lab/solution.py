"""Your code for the Robot branch: fill in every ``# BEGIN TODO n`` ... ``# END TODO n`` block.

Units: metres, seconds, radians. Angles counter-clockwise, ``yaw = 0`` along +x.
Grids are indexed ``occ[i, j]`` with ``i`` along x and ``j`` along y (see ``world.GridSpec``).

TODO 1  fk_2link, ik_2link                 arm kinematics (2 revolute joints)
TODO 2  inflate_grid, scan_to_grid         occupancy grid from a LiDAR scan
TODO 3  astar                              grid planner, 8-connected
TODO 4  rrt_star                           sampling planner
TODO 5  shortcut, path_curvature           smoothing and the curvature it leaves
TODO 6  pure_pursuit                       steering law for a unicycle
TODO 7  navigate                           closed loop: follow a path until goal / contact / timeout
Bonus   navigate_replan                    plan on your own LiDAR map and replan while driving
"""
from __future__ import annotations

import heapq
import math

import numpy as np

from .world import (DT, ROBOT_RADIUS, V_MAX, W_MAX, GridSpec, grid_segment_free, lidar_scan, resample,
                    unicycle_step, wrap)

__all__ = ["fk_2link", "ik_2link", "inflate_grid", "scan_to_grid", "astar", "rrt_star", "shortcut",
           "path_curvature", "pure_pursuit", "navigate", "navigate_replan"]


# ============================================================================ TODO 1 · arm kinematics
def fk_2link(q, l1: float = 0.4, l2: float = 0.3) -> np.ndarray:
    """Forward kinematics of a planar arm with two revolute joints, base at the origin.

    Args:
        q: Joint angles ``(q1, q2)``; ``q2`` is measured relative to link 1.
        l1, l2: Link lengths (m).

    Returns:
        End-effector position ``array([x, y])``.
    """
    # BEGIN TODO 1
    q1, q2 = float(q[0]), float(q[1])
    # Khâu 1 quay góc q1 từ trục x; khâu 2 quay thêm q2 so với khâu 1, nên hướng tuyệt đối của khâu 2 là q1 + q2.
    x = l1 * math.cos(q1) + l2 * math.cos(q1 + q2)
    y = l1 * math.sin(q1) + l2 * math.sin(q1 + q2)
    return np.array([x, y])
    # END TODO 1


def ik_2link(x: float, y: float, l1: float = 0.4, l2: float = 0.3, elbow_up: bool = True):
    """Analytic inverse kinematics of the same arm.

    Returns:
        ``array([q1, q2])`` that reaches ``(x, y)``, or ``None`` if the point is out of reach.
        ``elbow_up=True`` picks the solution with ``q2 <= 0`` (elbow above the line base -> target for a target on +x).
        Both angles wrapped to ``[-pi, pi)``.
    """
    # BEGIN TODO 1
    r2 = x * x + y * y
    r = math.sqrt(r2)
    # Với tới được khi |l1 - l2| <= r <= l1 + l2 (vành khuyên); dung sai nhỏ để điểm đúng mép vẫn được nhận.
    if r > l1 + l2 + 1e-9 or r < abs(l1 - l2) - 1e-9:
        return None
    # Luật cos trong tam giác (gốc, khuỷu, đầu tay): r^2 = l1^2 + l2^2 + 2 l1 l2 cos(q2).
    c2 = (r2 - l1 * l1 - l2 * l2) / (2.0 * l1 * l2)
    c2 = min(1.0, max(-1.0, c2))              # kẹp sai số làm tròn để acos không lỗi ở mép tầm với
    q2 = math.acos(c2)                        # nghiệm q2 >= 0 (khuỷu xuống)
    if elbow_up:
        q2 = -q2                              # nghiệm đối xứng q2 <= 0 (khuỷu lên)
    # q1 = hướng tới đích trừ góc lệch do khâu 2 gây ra (góc của vector (l1 + l2 cos q2, l2 sin q2)).
    q1 = math.atan2(y, x) - math.atan2(l2 * math.sin(q2), l1 + l2 * math.cos(q2))
    return np.array([float(wrap(q1)), float(wrap(q2))])
    # END TODO 1


# ============================================================================ TODO 2 · occupancy grid
def inflate_grid(occ, res: float, radius: float):
    """Grow every occupied cell by a disc of ``radius`` metres (a cell is occupied if its centre is within
    ``radius`` of an occupied cell centre). ``radius <= 0`` returns a copy."""
    # BEGIN TODO 2
    occ = np.asarray(occ, bool)
    out = occ.copy()                              # luôn trả bản sao, không sửa lưới đầu vào
    if radius <= 0:
        return out
    rc = radius / res                             # bán kính tính theo số ô
    k = int(math.floor(rc + 1e-9))                # độ lệch ô lớn nhất cần xét theo mỗi trục
    nx, ny = occ.shape
    for di in range(-k, k + 1):
        for dj in range(-k, k + 1):
            if (di == 0 and dj == 0) or di * di + dj * dj > rc * rc + 1e-9:
                continue                          # bỏ tâm (đã có trong bản sao) và các ô ngoài đĩa
            # Dịch cả lưới đi (di, dj): ô (i, j) bị chiếm thì ô (i + di, j + dj) cũng bị chiếm.
            out[max(di, 0):nx + min(di, 0), max(dj, 0):ny + min(dj, 0)] |= \
                occ[max(-di, 0):nx - max(di, 0), max(-dj, 0):ny - max(dj, 0)]
    return out
    # END TODO 2


def scan_to_grid(ranges, angles, pose, spec: GridSpec, max_range: float = 6.0, inflate: float = 0.0, occ=None):
    """Mark the end point of every beam that hit something (``range < max_range``) as occupied, then inflate.

    Args:
        ranges, angles: From ``world.lidar_scan`` (angles relative to the robot heading).
        pose: Robot pose ``(x, y, yaw)`` at the time of the scan.
        spec: Grid geometry; end points outside the grid are ignored.
        inflate: Inflation radius (m) applied with ``inflate_grid``.
        occ: Optional existing grid (hits before inflation) to add to; it is not modified.

    Returns:
        ``(hits, occ_inflated)``: the raw hit grid (use it as ``occ`` for the next scan) and the inflated grid.
    """
    # BEGIN TODO 2
    hits = np.zeros(spec.shape, bool) if occ is None else np.array(occ, bool, copy=True)   # không sửa lưới cũ
    ranges = np.asarray(ranges, float)
    angles = np.asarray(angles, float)
    hit = ranges < max_range                      # tia bằng max_range là không gặp gì, bỏ qua
    # Góc tia là tương đối với hướng robot, nên góc trong hệ thế giới = yaw + angle.
    x = pose[0] + ranges[hit] * np.cos(pose[2] + angles[hit])
    y = pose[1] + ranges[hit] * np.sin(pose[2] + angles[hit])
    # Chỉ số ô = floor((toạ độ - gốc lưới) / res); i theo x, j theo y.
    i = np.floor((x - spec.x0) / spec.res).astype(int)
    j = np.floor((y - spec.y0) / spec.res).astype(int)
    inside = (i >= 0) & (i < spec.nx) & (j >= 0) & (j < spec.ny)   # điểm ngoài lưới bị bỏ
    hits[i[inside], j[inside]] = True
    return hits, inflate_grid(hits, spec.res, inflate)
    # END TODO 2


# ============================================================================ TODO 3 · A*
def astar(occ, start, goal):
    """A* on an 8-connected grid.

    Moves cost 1 (straight) or sqrt(2) (diagonal); a diagonal move is allowed only if both side cells are free
    (no corner cutting). Use an admissible heuristic (octile or Euclidean distance).

    Args:
        occ: Bool grid, ``True`` = blocked.
        start, goal: Cells ``(i, j)``.

    Returns:
        ``(path, n_expanded)``: list of cells from start to goal inclusive (``None`` if no path or if start/goal
        is blocked or outside the grid) and the number of cells popped from the open list.
    """
    # BEGIN TODO 3
    occ = np.asarray(occ, bool)
    nx, ny = occ.shape
    start, goal = (int(start[0]), int(start[1])), (int(goal[0]), int(goal[1]))

    def blocked(c):                               # ngoài lưới cũng coi như bị chặn
        return not (0 <= c[0] < nx and 0 <= c[1] < ny) or occ[c]

    if blocked(start) or blocked(goal):
        return None, 0

    SQ2 = math.sqrt(2.0)

    def h(c):                                     # heuristic octile: chi phí thật trên lưới trống, không bao giờ vượt quá
        dx, dy = abs(c[0] - goal[0]), abs(c[1] - goal[1])
        return max(dx, dy) + (SQ2 - 1.0) * min(dx, dy)

    moves = [(1, 0, 1.0), (-1, 0, 1.0), (0, 1, 1.0), (0, -1, 1.0),
             (1, 1, SQ2), (1, -1, SQ2), (-1, 1, SQ2), (-1, -1, SQ2)]
    g = {start: 0.0}                              # chi phí tốt nhất đã biết từ start tới mỗi ô
    parent = {start: None}                        # để truy ngược đường
    closed = set()                                # ô đã mở rộng (đã chốt chi phí)
    tie = 0                                       # bộ đếm phá hoà, giữ thứ tự cố định khi f và h bằng nhau
    open_heap = [(h(start), h(start), tie, start)]
    n_expanded = 0
    while open_heap:
        _, _, _, cur = heapq.heappop(open_heap)
        if cur in closed:                         # bản ghi cũ (đã có đường rẻ hơn), bỏ qua
            continue
        closed.add(cur)
        n_expanded += 1
        if cur == goal:                           # lấy goal ra khỏi hàng đợi = đã có đường tối ưu
            path = []
            while cur is not None:
                path.append(cur)
                cur = parent[cur]
            return path[::-1], n_expanded
        for di, dj, cost in moves:
            nb = (cur[0] + di, cur[1] + dj)
            if blocked(nb) or nb in closed:
                continue
            # Không cắt góc: đi chéo chỉ khi cả hai ô cạnh (đi ngang trước / đi dọc trước) đều trống.
            if di != 0 and dj != 0 and (blocked((cur[0] + di, cur[1])) or blocked((cur[0], cur[1] + dj))):
                continue
            ng = g[cur] + cost
            if ng < g.get(nb, math.inf):          # tìm được đường rẻ hơn tới nb
                g[nb] = ng
                parent[nb] = cur
                tie += 1
                heapq.heappush(open_heap, (ng + h(nb), h(nb), tie, nb))
    return None, n_expanded                       # hàng đợi rỗng mà chưa tới goal: không có đường
    # END TODO 3


# ============================================================================ TODO 4 · RRT*
def rrt_star(is_free, start, goal, bounds, rng, n_iter: int = 1500, step: float = 0.5, radius: float = 1.0,
             goal_bias: float = 0.1, goal_tol: float = 0.3):
    """RRT* in the plane.

    Each iteration: sample a point (the goal with probability ``goal_bias``, else uniform in ``bounds``), steer
    from the nearest node at most ``step`` m towards it, and if ``is_free(nearest, new)``:
    choose the parent among the nodes within ``radius`` that gives the lowest cost-to-come through a free segment,
    then rewire those neighbours through the new node when that lowers their cost.
    Keep iterating after the goal is first reached (that is what makes it RRT*, not RRT).

    Args:
        is_free: ``is_free(a, b) -> bool`` for the straight segment ``a -> b``.
        start, goal: ``(x, y)``.
        bounds: ``(xmin, ymin, xmax, ymax)``.
        rng: ``np.random.Generator`` (use only this for randomness).
        goal_tol: A node within this distance of the goal with a free segment to it can finish the path.

    Returns:
        ``(path, info)``: ``path`` is an ``(N, 2)`` array from start to exactly ``goal`` (``None`` if not found);
        ``info = {"n_nodes": int, "cost": float (path length, inf if none), "first_iter": int or None}``
        where ``first_iter`` is the iteration at which the goal was first reached.
    """
    # BEGIN TODO 4
    start = np.asarray(start, float)[:2]
    goal = np.asarray(goal, float)[:2]
    lo = np.array([bounds[0], bounds[1]], float)
    hi = np.array([bounds[2], bounds[3]], float)
    nodes = np.zeros((n_iter + 1, 2))             # toạ độ các nút (cấp phát trước, dùng n phần tử đầu)
    cost = np.zeros(n_iter + 1)                   # chi phí từ start tới mỗi nút theo cây
    parent = np.full(n_iter + 1, -1, int)         # chỉ số nút cha, -1 cho gốc
    children = [[] for _ in range(n_iter + 1)]    # danh sách con, để cập nhật chi phí cả nhánh khi nối lại
    nodes[0] = start
    n = 1
    goal_nodes = []                               # các nút nối thẳng tới goal được
    first_iter = None

    def propagate(k, delta):                      # chi phí nút k giảm delta -> mọi hậu duệ cũng giảm delta
        stack = [k]
        while stack:
            u = stack.pop()
            cost[u] -= delta
            stack.extend(children[u])

    for it in range(n_iter):
        # 1. Lấy mẫu: với xác suất goal_bias lấy chính goal, còn lại lấy đều trong bounds.
        sample = goal if rng.random() < goal_bias else rng.uniform(lo, hi)
        # 2. Nút gần mẫu nhất.
        d_all = np.linalg.norm(nodes[:n] - sample, axis=1)
        near = int(np.argmin(d_all))
        d = d_all[near]
        if d < 1e-12:
            continue
        # 3. Steer: đi từ nút gần nhất về phía mẫu tối đa `step` m.
        new = nodes[near] + (sample - nodes[near]) * (min(step, d) / d)
        if not is_free(nodes[near], new):
            continue
        # 4. Chọn cha (khác RRT): trong các nút cách `new` không quá `radius`, chọn nút cho cost-to-come nhỏ nhất
        #    qua một đoạn thẳng trống. Duyệt theo chi phí tăng dần, gặp đoạn trống đầu tiên là dừng.
        d_new = np.linalg.norm(nodes[:n] - new, axis=1)
        nbrs = np.flatnonzero(d_new <= radius)
        best, best_cost = near, cost[near] + float(d_new[near])   # nút gần nhất luôn hợp lệ (đã kiểm ở trên)
        for k in nbrs[np.argsort(cost[nbrs] + d_new[nbrs], kind="stable")]:
            c = cost[k] + float(d_new[k])
            if c >= best_cost:
                break
            if is_free(nodes[k], new):
                best, best_cost = int(k), c
                break
        # Thêm nút mới vào cây.
        m = n
        nodes[m], cost[m], parent[m] = new, best_cost, best
        children[best].append(m)
        n += 1
        # 5. Nối lại (khác RRT): hàng xóm nào đi qua `new` rẻ hơn thì đổi cha thành `new`.
        for k in nbrs:
            k = int(k)
            if k == best:
                continue
            c = cost[m] + float(d_new[k])
            if c < cost[k] - 1e-12 and is_free(new, nodes[k]):
                children[parent[k]].remove(k)
                parent[k] = m
                children[m].append(k)
                propagate(k, cost[k] - c)
        # 6. Chạm goal: nút mới đủ gần và nối thẳng được. Ghi lại nhưng KHÔNG dừng (RRT* tiếp tục cải thiện).
        if np.linalg.norm(new - goal) <= goal_tol and is_free(new, goal):
            goal_nodes.append(m)
            if first_iter is None:
                first_iter = it

    if not goal_nodes:
        return None, {"n_nodes": int(n), "cost": math.inf, "first_iter": None}
    # Chọn nút kết thúc tốt nhất theo chi phí hiện tại của cây (đã cập nhật sau các lần nối lại).
    end = min(goal_nodes, key=lambda k: cost[k] + float(np.linalg.norm(nodes[k] - goal)))
    pts = []
    k = end
    while k != -1:
        pts.append(nodes[k])
        k = parent[k]
    pts = pts[::-1]
    if np.linalg.norm(pts[-1] - goal) > 1e-12:    # tránh lặp điểm khi nút cuối trùng goal
        pts.append(goal)
    path = np.array(pts)
    length = float(np.sum(np.linalg.norm(np.diff(path, axis=0), axis=1)))   # độ dài thật của đường trả về
    return path, {"n_nodes": int(n), "cost": length, "first_iter": first_iter}
    # END TODO 4


# ============================================================================ TODO 5 · smoothing
def shortcut(path, is_free, rng, n_iter: int = 200):
    """Random shortcutting: pick two points on the path, and if the straight segment between them is free,
    replace everything in between by that segment. The first and last points never move.

    Returns:
        ``(N, 2)`` array, never longer than the input path.
    """
    # BEGIN TODO 5
    p = np.array(path, float, copy=True)          # làm trên bản sao, không sửa đường đầu vào
    for _ in range(n_iter):
        if len(p) < 3:                            # chỉ còn 2 điểm (một đoạn thẳng): không cắt thêm được
            break
        i, j = sorted(int(t) for t in rng.choice(len(p), size=2, replace=False))   # hai chỉ số khác nhau
        if j - i < 2:                             # kề nhau: không có điểm nào ở giữa để bỏ
            continue
        if is_free(p[i], p[j]):
            # Bỏ mọi điểm giữa i và j, nối thẳng p[i] -> p[j]. Điểm 0 và điểm cuối không bao giờ bị bỏ
            # vì chúng chỉ có thể là i hoặc j. Bất đẳng thức tam giác: đoạn thẳng không dài hơn đường gấp khúc.
            p = np.vstack([p[:i + 1], p[j:]])
    return p
    # END TODO 5


def path_curvature(path, spacing: float = 0.05) -> np.ndarray:
    """Curvature (1/m) along the path after ``world.resample(path, spacing)``.

    For three consecutive points ``a, b, c`` use the Menger curvature ``4 * area(a, b, c) / (|ab| |bc| |ca|)``
    with a sign: positive for a left turn. Returns an array with one value per interior point
    (empty if fewer than 3 points).
    """
    # BEGIN TODO 5
    p = resample(path, spacing)                   # điểm cách đều nhau, độ cong không phụ thuộc cách chia đường gốc
    if len(p) < 3:
        return np.zeros(0)
    a, b, c = p[:-2], p[1:-1], p[2:]              # mọi bộ ba điểm liên tiếp, tính cùng lúc
    ab, bc = b - a, c - b
    cross = ab[:, 0] * bc[:, 1] - ab[:, 1] * bc[:, 0]   # = 2 * diện tích có dấu; > 0 khi rẽ trái
    denom = np.linalg.norm(ab, axis=1) * np.linalg.norm(bc, axis=1) * np.linalg.norm(c - a, axis=1)
    k = np.zeros(len(b))
    ok = denom > 1e-12                            # bỏ bộ ba có điểm trùng nhau (tránh chia 0)
    k[ok] = 2.0 * cross[ok] / denom[ok]           # 4 * area / (|ab||bc||ca|) với area = cross / 2
    return k
    # END TODO 5


# ============================================================================ TODO 6 · pure pursuit
def pure_pursuit(pose, path, idx: int, lookahead: float, v_ref: float = 0.6, w_max: float = W_MAX):
    """Pure pursuit for a unicycle.

    1. Move ``idx`` forward (never backward) to the path point closest to the robot, searching only a short
       window ahead (at most ``2 * lookahead`` m of path) so a path that comes back near itself is not skipped.
    2. Target = first path point at least ``lookahead`` m from the robot, searching forward from ``idx``;
       if none is that far, the last point.
    3. ``alpha`` = bearing of the target in the robot frame. If ``|alpha| > pi/2`` turn in place:
       ``v = 0, w = w_max * sign(alpha)``. Otherwise ``w = 2 v_ref sin(alpha) / L`` with ``L`` the distance to the
       target; if ``|w| > w_max`` clip it and lower ``v`` so the turning radius stays the same.

    Args:
        pose: ``(x, y, yaw)``.
        path: ``(N, 2)`` points, densely spaced (use ``world.resample``).

    Returns:
        ``(v, w, idx, target)``.
    """
    # BEGIN TODO 6
    path = np.asarray(path, float)
    x, y, yaw = float(pose[0]), float(pose[1]), float(pose[2])
    xy = np.array([x, y])
    n = len(path)
    idx = int(min(max(idx, 0), n - 1))
    # 1. Cửa sổ tìm điểm gần nhất: từ idx đi tới tối đa 2 * lookahead m dọc đường.
    seg = np.linalg.norm(np.diff(path, axis=0), axis=1)          # độ dài từng đoạn nhỏ của đường
    end, s = idx, 0.0
    while end + 1 < n and s + seg[end] <= 2.0 * lookahead:
        s += seg[end]
        end += 1
    d = np.linalg.norm(path[idx:end + 1] - xy, axis=1)
    idx = idx + int(np.argmin(d))                 # chỉ tìm từ idx trở đi nên idx không bao giờ lùi
    # 2. Điểm đích: điểm đầu tiên từ idx trở đi cách robot ít nhất lookahead; không có thì lấy điểm cuối.
    far = np.flatnonzero(np.linalg.norm(path[idx:] - xy, axis=1) >= lookahead)
    target = path[idx + int(far[0])] if len(far) else path[-1]
    # 3. Góc alpha của điểm đích trong hệ toạ độ robot, và khoảng cách L tới nó.
    dx, dy = target[0] - x, target[1] - y
    L = math.hypot(dx, dy)
    if L < 1e-9:                                  # đã đứng đúng trên điểm cuối: không cần đi
        return 0.0, 0.0, idx, target.copy()
    alpha = float(wrap(math.atan2(dy, dx) - yaw))
    if abs(alpha) > math.pi / 2:                  # điểm đích ở phía sau: quay tại chỗ về phía nó
        return 0.0, math.copysign(w_max, alpha), idx, target.copy()
    # Cung tròn đi qua robot (tiếp tuyến với hướng đi) và điểm đích có độ cong 2 sin(alpha) / L.
    v = v_ref
    w = 2.0 * v * math.sin(alpha) / L             # w = v * kappa
    if abs(w) > w_max:                            # quay quá nhanh: kẹp w, giảm v cùng tỉ lệ để giữ R = v / w
        v = v * w_max / abs(w)
        w = math.copysign(w_max, w)
    return v, w, idx, target.copy()
    # END TODO 6


# ============================================================================ TODO 7 · closed loop
def navigate(world, path, lookahead: float = 0.6, v_ref: float = 0.6, max_time: float = 60.0, goal_tol: float = 0.15,
             start_pose=None):
    """Follow ``path`` with ``pure_pursuit`` on the simulated robot until one of:

    * ``"goal"``: the robot centre is within ``goal_tol`` of the last path point,
    * ``"collision"``: ``world.collides(xy)`` after a step (stop there),
    * ``"timeout"``: ``max_time`` seconds elapsed.

    Steps: resample the path every 0.05 m; state ``[x, y, yaw, v, w]`` starts at ``start_pose`` (default
    ``world.start``) at rest; each step call ``pure_pursuit`` then ``unicycle_step`` from ``world.py`` (time step ``DT``).
    Within ``lookahead`` of the goal, scale ``v_ref`` by ``distance / lookahead`` (but at least 0.1 m/s) so the
    robot does not overshoot.

    Returns:
        ``{"status": str, "time": float, "traj": (T+1, 5) array of states including the start}``.
    """
    # BEGIN TODO 7
    p = resample(path, 0.05)                      # đường dày đặc cho pure pursuit
    goal = p[-1]
    sp = world.start if start_pose is None else start_pose
    state = np.array([sp[0], sp[1], sp[2], 0.0, 0.0], float)   # [x, y, yaw, v, w], đứng yên lúc đầu
    traj = [state.copy()]
    idx = 0
    n_steps = int(round(max_time / DT))           # số bước tối đa (20 Hz)
    status = "timeout"
    for _ in range(n_steps):
        dist = float(np.linalg.norm(state[:2] - goal))
        # Gần đích (trong vòng lookahead): giảm tốc tỉ lệ khoảng cách, nhưng không dưới 0,1 m/s để vẫn tới nơi.
        v_cmd = v_ref if dist >= lookahead else max(0.1, v_ref * dist / lookahead)
        v, w, idx, _ = pure_pursuit(state[:3], p, idx, lookahead, v_cmd)
        state = unicycle_step(state, v, w, DT)    # simulator lo giới hạn gia tốc, v_max, w_max
        traj.append(state)
        if world.collides(state[:2]):             # chạm vật cản sau bước này: dừng
            status = "collision"
            break
        if np.linalg.norm(state[:2] - goal) <= goal_tol:
            status = "goal"
            break
    traj = np.array(traj)
    return {"status": status, "time": (len(traj) - 1) * DT, "traj": traj}
    # END TODO 7


# ============================================================================ Bonus · plan on your own map
def navigate_replan(world, lookahead: float = 0.6, v_ref: float = 0.6, res: float = 0.05,
                    inflate: float = ROBOT_RADIUS + 0.05, noise_std: float = 0.0, replan_every: float = 1.0,
                    max_time: float = 90.0, goal_tol: float = 0.15, seed: int = 0, n_beams: int = 180):
    """Drive from ``world.start`` to ``world.goal`` WITHOUT the prior map: the robot starts with an empty grid
    (unknown = free), scans with ``lidar_scan(world, pose, n_beams, noise_std=noise_std, rng=...)``, adds the hits
    with your ``scan_to_grid``, plans with your ``astar`` on the inflated grid and follows with ``pure_pursuit``.
    Every ``replan_every`` seconds it scans again and replans from where it is. If the robot's own cell or the goal
    cell becomes blocked in the inflated grid, clear a disc of ``inflate`` around it before planning.

    Returns:
        ``{"status": "goal"|"collision"|"timeout"|"no_path", "time", "traj", "n_replans", "map_hits": int}``.
    """
    # BEGIN BONUS
    x0, y0, x1, y1 = world.bounds
    spec = GridSpec(x0, y0, res, int(math.ceil((x1 - x0) / res)), int(math.ceil((y1 - y0) / res)))
    rng = np.random.default_rng(seed)             # nhiễu LiDAR tái lập được theo seed
    goal = np.asarray(world.goal, float)[:2]
    goal_cell = spec.to_cell(goal)
    state = np.array([world.start[0], world.start[1], world.start[2], 0.0, 0.0], float)
    traj = [state.copy()]
    hits = None                                   # lưới điểm chạm thô, cộng dồn qua các lượt quét
    p, idx = None, 0                              # đường đang bám (đã lấy mẫu lại) và chỉ số pure pursuit
    n_replans = 0
    every = max(1, int(round(replan_every / DT)))  # số bước giữa hai lần quét + lập kế hoạch
    n_steps = int(round(max_time / DT))
    status = "timeout"

    def clear_disc(grid, xy):                     # xoá các ô có tâm cách xy không quá `inflate`
        ci, cj = spec.to_cell(xy)
        k = int(math.ceil(inflate / res)) + 1
        i0, i1 = max(ci - k, 0), min(ci + k + 1, spec.nx)
        j0, j1 = max(cj - k, 0), min(cj + k + 1, spec.ny)
        if i0 >= i1 or j0 >= j1:
            return
        ii, jj = np.meshgrid(np.arange(i0, i1), np.arange(j0, j1), indexing="ij")
        cx = x0 + (ii + 0.5) * res
        cy = y0 + (jj + 0.5) * res
        grid[i0:i1, j0:j1] &= (cx - xy[0]) ** 2 + (cy - xy[1]) ** 2 > inflate ** 2

    for k in range(n_steps):
        if k % every == 0:
            # Quét LiDAR từ tư thế hiện tại, cộng điểm chạm vào bản đồ tự dựng, làm phồng.
            ranges, angles = lidar_scan(world, state[:3], n_beams, noise_std=noise_std, rng=rng)
            hits, occ = scan_to_grid(ranges, angles, state[:3], spec, inflate=inflate, occ=hits)
            here = spec.to_cell(state[:2])
            # Ô của robot hoặc của đích bị chặn (do làm phồng hay nhiễu) thì A* không chạy được: xoá một đĩa quanh nó.
            if spec.inside(here) and occ[here]:
                clear_disc(occ, state[:2])
            if spec.inside(goal_cell) and occ[goal_cell]:
                clear_disc(occ, goal)
            cells, _ = astar(occ, here, goal_cell)
            n_replans += 1
            if cells is not None:
                new_path = spec.to_xy(np.array(cells)).reshape(-1, 2)
                new_path[0], new_path[-1] = state[:2], goal   # bắt đầu đúng chỗ robot, kết thúc đúng đích
                p, idx = resample(new_path, 0.05), 0
            elif p is None:                       # chưa từng có đường nào: chịu thua
                status = "no_path"
                break
            # Có đường cũ mà lần này không tìm được thì đi tiếp đường cũ, lần quét sau thử lại.
        dist = float(np.linalg.norm(state[:2] - goal))
        v_cmd = v_ref if dist >= lookahead else max(0.1, v_ref * dist / lookahead)
        v, w, idx, _ = pure_pursuit(state[:3], p, idx, lookahead, v_cmd)
        state = unicycle_step(state, v, w, DT)
        traj.append(state)
        if world.collides(state[:2]):
            status = "collision"
            break
        if np.linalg.norm(state[:2] - goal) <= goal_tol:
            status = "goal"
            break
    traj = np.array(traj)
    return {"status": status, "time": (len(traj) - 1) * DT, "traj": traj, "n_replans": n_replans,
            "map_hits": int(hits.sum()) if hits is not None else 0}
    # END BONUS
