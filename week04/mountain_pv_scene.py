"""第 4 周：山地光伏巡检的合成几何，单位为米，x 向东、y 向北、z 向上。

连续地形用于净空查询，DEM 仅用于显示与采样统计。所有参数均为模拟值。
在项目根运行 python -B -m week04.mountain_pv_scene --save week04/outputs/mountain_pv_scene.html
"""

import argparse
from dataclasses import asdict, dataclass
import json
from math import atan, ceil, cos, degrees, dist, exp, hypot, isfinite, radians, sin
from pathlib import Path
from random import Random


Point = tuple[float, float, float]


@dataclass(frozen=True)
class SceneConfig:
    seed: int = 42
    width: float = 400
    height: float = 400
    s_x: float = 0.06
    s_y: float = 0.04
    n_hills: int = 5
    pw: float = 14
    pd: float = 4
    tilt_deg: float = 25
    h_mount: float = 1.5
    buffer_m: float = 3
    n_faults: int = 60
    inspect_offset: float = 12
    dem_step_m: float = 4

    def __post_init__(self):
        if not all(map(isfinite, asdict(self).values())):
            raise ValueError("参数必须有限")
        if min(self.width, self.height, self.pw, self.pd, self.h_mount,
               self.inspect_offset, self.dem_step_m) <= 0:
            raise ValueError("尺寸、支架高度、拍照偏移和步长必须为正")
        if not 0 <= self.tilt_deg < 90 or self.buffer_m < 0:
            raise ValueError("倾角须在 [0, 90) 内，缓冲距离不能为负")
        if any(not isinstance(n, int) or n < 0 for n in (self.n_hills, self.n_faults)):
            raise ValueError("山丘和故障数量应为非负整数")


@dataclass(frozen=True)
class Hill:
    cx: float
    cy: float
    amplitude: float
    sigma: float

    def elevation(self, x, y):
        radius_sq = (x - self.cx) ** 2 + (y - self.cy) ** 2
        return self.amplitude * exp(-radius_sq / (2 * self.sigma ** 2))


@dataclass(frozen=True)
class Panel:
    panel_id: int
    center: Point
    corners: tuple[Point, ...]
    tilt_deg: float
    terrain_z: float


@dataclass(frozen=True)
class Fault:
    panel_id: int
    p_fault: Point
    p_inspect: Point


@dataclass(frozen=True)
class Box:
    """闭盒。禁飞区的上下界仅用于绘图，查询时忽略高度。"""

    name: str
    x_min: float
    x_max: float
    y_min: float
    y_max: float
    z_min: float
    z_max: float

    def intersects(self, p1, p2, margin, vertical=False):
        """逐轴求线段参数 t 的公共区间，单点接触也算碰撞。"""
        bounds = [(self.x_min, self.x_max), (self.y_min, self.y_max)]
        if not vertical:
            bounds.append((self.z_min, self.z_max))
        enter, leave = 0.0, 1.0
        for a, b, (lo, hi) in zip(p1, p2, bounds):
            lo -= margin
            hi += margin
            if a == b:
                if not lo <= a <= hi:
                    return False
                continue
            t1, t2 = (lo - a) / (b - a), (hi - a) / (b - a)
            enter = max(enter, min(t1, t2))
            leave = min(leave, max(t1, t2))
            if enter > leave:
                return False
        return True


def _axis(length, step):
    """最后一格可以缩短，保证覆盖右边界。"""
    if not isfinite(step) or step <= 0:
        raise ValueError("步长必须为正且有限")
    return [i * step for i in range(ceil(length / step))] + [length]


class MountainPVScene:
    def __init__(self, config: SceneConfig):
        self.config = c = config
        rng = Random(c.seed)
        self.hills = [Hill(rng.uniform(.15, .85) * c.width, rng.uniform(.15, .85) * c.height,
                           rng.uniform(18, 42), rng.uniform(45, 85)) for _ in range(c.n_hills)]
        self.xs, self.ys, self.Z = self.sample_dem_grid(c.dem_step_m)
        self.max_slope_deg = max(self.eval_slope_deg(x, y) for x in self.xs for y in self.ys)
        self.z_min = min(map(min, self.Z))
        self.z_max = max(map(max, self.Z))
        self.airspace_top = self.z_max + max(45, c.h_mount + c.inspect_offset + 10)
        # 平面布局按默认 400 米方形归一化，缩放场区时保留相对位置。
        self.obstacles = [
            self._box("逆变站 1", 74, 90, 82, 95, 10),
            self._box("逆变站 2", 315, 331, 242, 255, 10),
            self._box("升压站", 207, 231, 57, 77, 16),
            self._box("杆塔 1", 111, 115, 301, 305, 32),
            self._box("杆塔 2", 280, 284, 330, 334, 32),
        ]
        self.nfzs = [self._box("禁飞区 1", 140, 200, 210, 270),
                     self._box("禁飞区 2", 260, 310, 110, 165)]
        x, y = c.width / 20, c.height / 20
        self.depot = (x, y, self.eval_terrain_z(x, y) + .5)
        self.panels = list(self._place_panels())
        if c.n_faults > len(self.panels):
            raise ValueError(f"有效面板只有 {len(self.panels)} 组，无法抽取 {c.n_faults} 个故障")
        self.faults = []
        for panel in rng.sample(self.panels, c.n_faults):
            x, y, z = panel.center
            self.faults.append(Fault(panel.panel_id, panel.center, (x, y, z + c.inspect_offset)))

    def eval_terrain_z(self, x, y):
        """斜平面叠加各向同性高斯丘，坐标可连续取值。"""
        return self.config.s_x * x + self.config.s_y * y + sum(
            hill.elevation(x, y) for hill in self.hills
        )

    def eval_terrain_gradient(self, x, y):
        """高斯项对 x 的导数为该项乘以 (cx-x)/sigma²，y 同理。"""
        dx, dy = self.config.s_x, self.config.s_y
        for hill in self.hills:
            factor = hill.elevation(x, y) / hill.sigma ** 2
            dx += (hill.cx - x) * factor
            dy += (hill.cy - y) * factor
        return dx, dy

    def eval_slope_deg(self, x, y):
        return degrees(atan(hypot(*self.eval_terrain_gradient(x, y))))

    def sample_dem_grid(self, step_m=4):
        """返回东西轴、南北轴及按 Z[行 y][列 x] 排列的高程。"""
        xs = _axis(self.config.width, step_m)
        ys = _axis(self.config.height, step_m)
        return xs, ys, [[self.eval_terrain_z(x, y) for x in xs] for y in ys]

    def _box(self, name, left, right, south, north, height=None):
        c = self.config
        x0, x1 = left * c.width / 400, right * c.width / 400
        y0, y1 = south * c.height / 400, north * c.height / 400
        # 坡地基础埋到足迹内地表下界：每座丘的最小值在最远角点。
        corners = [(x, y) for x in (x0, x1) for y in (y0, y1)]
        base = min(c.s_x * x + c.s_y * y for x, y in corners)
        base += sum(min(h.elevation(x, y) for x, y in corners) for h in self.hills)
        ground = self.eval_terrain_z((x0 + x1) / 2, (y0 + y1) / 2)
        top = self.airspace_top if height is None else ground + height
        return Box(name, x0, x1, y0, y1, base, top)

    def _place_panels(self):
        """东西向水平长边，南低北高。陡坡处舍弃会穿地的整组板。"""
        c = self.config
        angle = radians(c.tilt_deg)
        a, b, rise = c.pw / 2, c.pd * cos(angle) / 2, c.pd * sin(angle) / 2
        # 各轴二阶导绝对值 ≤ Σ A/σ²。每块分成 4×2 格，双线性插值
        # 最大误差 ≤ M(dx²+dy²)/8；节点净空超过此值即可保证整个板面离地。
        curvature = sum(h.amplitude / h.sigma ** 2 for h in self.hills)
        error = curvature * ((a / 2) ** 2 + b ** 2) / 8
        panel_id = 0
        for row in range(int(c.height // (c.pd + 3))):
            y = (row + .5) * (c.pd + 3)
            for col in range(int(c.width // (c.pw + 2))):
                x = (col + .5) * (c.pw + 2)
                if abs(x - self.depot[0]) <= a + 5 and abs(y - self.depot[1]) <= b + 5:
                    continue
                if any(x + a >= box.x_min - c.buffer_m and x - a <= box.x_max + c.buffer_m
                       and y + b >= box.y_min - c.buffer_m and y - b <= box.y_max + c.buffer_m
                       for box in self.obstacles + self.nfzs):
                    continue
                ground = self.eval_terrain_z(x, y)
                z = ground + c.h_mount
                if any(z + j * rise - self.eval_terrain_z(x + i * a / 2, y + j * b) <= error
                       for j in (-1, 0, 1) for i in (-2, -1, 0, 1, 2)):
                    continue
                corners = ((x-a, y-b, z-rise), (x+a, y-b, z-rise),
                           (x+a, y+b, z+rise), (x-a, y+b, z+rise))
                panel_id += 1
                yield Panel(panel_id, (x, y, z), corners, c.tilt_deg, ground)

    def terrain_clearance(self, point):
        x, y, z = point
        return z - self.eval_terrain_z(x, y)

    def is_point_safe(self, point, min_terrain_clearance=0, obstacle_margin=0, nfz_margin=0):
        """场界与最低净空允许取等号；扩张后的障碍及禁飞区边界禁止接触。"""
        return self.is_segment_safe(point, point, min_terrain_clearance,
                                    obstacle_margin=obstacle_margin, nfz_margin=nfz_margin)

    def is_segment_safe(self, p1, p2, min_terrain_clearance=0, step_m=1,
                        obstacle_margin=0, nfz_margin=0):
        """按三维弧长采样地形，含两端；零长段只查一点。无效步长抛 ValueError。

        地形检测分辨率受步长限制。实体和无限高禁飞区直接裁剪整段。
        """
        if not isfinite(step_m) or step_m <= 0:
            raise ValueError("步长必须为正且有限")
        for value in (min_terrain_clearance, obstacle_margin, nfz_margin):
            if not isfinite(value) or value < 0:
                raise ValueError("净空和边距必须非负且有限")
        for x, y, z in (p1, p2):
            if not (0 <= x <= self.config.width and 0 <= y <= self.config.height and isfinite(z)):
                return False
        if any(box.intersects(p1, p2, obstacle_margin) for box in self.obstacles):
            return False
        if any(box.intersects(p1, p2, nfz_margin, vertical=True) for box in self.nfzs):
            return False

        # 比较绝对高程，避免相减时把恰好达标的点舍入到阈值以下。
        def below_limit(point):
            x, y, z = point
            return z < self.eval_terrain_z(x, y) + min_terrain_clearance

        if below_limit(p1):
            return False
        if p1 == p2:
            return True
        if below_limit(p2):
            return False
        steps = ceil(dist(p1, p2) / step_m)
        for i in range(1, steps):
            point = tuple(a + (b - a) * (i / steps) for a, b in zip(p1, p2))
            if below_limit(point):
                return False
        return True

    def summary(self):
        """高程和坡度极值按配置的 DEM 步长统计。"""
        return dict(config=asdict(self.config), bounds_m=[[0, self.config.width], [0, self.config.height]],
                    dem_step_m=self.config.dem_step_m, z_min=self.z_min, z_max=self.z_max,
                    max_slope_deg=self.max_slope_deg, airspace_top=self.airspace_top,
                    counts=dict(hills=len(self.hills), panels=len(self.panels), obstacles=len(self.obstacles),
                                nfzs=len(self.nfzs), faults=len(self.faults), inspections=len(self.faults)),
                    depot=self.depot, faults=[asdict(f) for f in self.faults])

    def to_dict(self):
        return dict(self.summary(), hills=[asdict(h) for h in self.hills],
                    obstacles=[asdict(b) for b in self.obstacles], nfzs=[asdict(b) for b in self.nfzs],
                    panels=[asdict(p) for p in self.panels], dem=dict(xs=self.xs, ys=self.ys, Z=self.Z))


def build_scene(**kwargs):
    """例如 build_scene(seed=42, n_faults=60, inspect_offset=25)。"""
    return MountainPVScene(SceneConfig(**kwargs))


def build_figure(scene):
    """每类对象只建一条轨迹，八个图例项分别控制显隐。"""
    import plotly.graph_objects as go

    fig = go.Figure()
    coords = "东 %{x:.1f} m · 北 %{y:.1f} m<br>高程 %{z:.2f} m<extra></extra>"
    fig.add_trace(go.Surface(
        name="地形 DEM", showlegend=True, x=scene.xs, y=scene.ys, z=scene.Z,
        colorscale=[[0, "#90b9a5"], [.55, "#c8d8ad"], [1, "#f5dfb8"]],
        showscale=False, lighting=dict(ambient=.85, diffuse=.55, specular=.03),
        contours=dict(z=dict(show=True, project_z=True, color="#839c80", width=1,
                             start=0, end=scene.z_max, size=10)),
        hovertemplate="地表<br>" + coords,
    ))

    def add_mesh(name, groups, faces, color, opacity=1):
        vertices, triangles, labels = [], [], []
        for label, points in groups:
            # 每个局部网格的三角形索引都要加上此前累积的顶点数。
            offset = len(vertices)
            vertices.extend(points)
            labels.extend([label] * len(points))
            triangles.extend((offset + a, offset + b, offset + c) for a, b, c in faces)
        x, y, z = zip(*vertices) if vertices else ([], [], [])
        i, j, k = zip(*triangles) if triangles else ([], [], [])
        fig.add_trace(go.Mesh3d(
            name=name, showlegend=True, x=x, y=y, z=z, i=i, j=j, k=k,
            color=color, opacity=opacity, flatshading=True, text=labels,
            hovertemplate="%{text}<br>" + coords,
        ))

    panels = [(f"面板 {p.panel_id} · 南倾 {p.tilt_deg}°", p.corners) for p in scene.panels]
    add_mesh("光伏阵列", panels, [(0, 1, 2), (0, 2, 3)], "#164786")
    faces = [(0, 2, 1), (0, 3, 2), (4, 5, 6), (4, 6, 7)]
    for a in range(4):
        b = (a + 1) % 4
        faces.extend([(a, b, b + 4), (a, b + 4, a + 4)])
    for boxes, name, color, opacity in [(scene.obstacles, "实体障碍", "#364153", 1),
                                        (scene.nfzs, "垂直禁飞区", "#ea273c", .28)]:
        groups = []
        for box in boxes:
            footprint = [(box.x_min, box.y_min), (box.x_max, box.y_min),
                         (box.x_max, box.y_max), (box.x_min, box.y_max)]
            points = [(x, y, z) for z in (box.z_min, box.z_max) for x, y in footprint]
            note = "全高度禁飞" if boxes is scene.nfzs else f"顶部 {box.z_max:.2f} m"
            groups.append((f"{box.name} · {note}", points))
        add_mesh(name, groups, faces, color, opacity)

    def markers(name, points, labels, symbol, color, size):
        x, y, z = zip(*points) if points else ([], [], [])
        fig.add_trace(go.Scatter3d(
            x=x, y=y, z=z, mode="markers", name=name, showlegend=True, text=labels,
            marker=dict(symbol=symbol, color=color, size=size, line=dict(color="white", width=1)),
            customdata=[scene.terrain_clearance(p) for p in points],
            hovertemplate=name + " %{text}<br>净空 %{customdata:.2f} m<br>" + coords,
        ))

    labels = [f"{i} · 面板 {f.panel_id}" for i, f in enumerate(scene.faults, 1)]
    markers("故障点", [f.p_fault for f in scene.faults], labels, "circle", "#ff7900", 4)
    markers("拍照航点", [f.p_inspect for f in scene.faults], labels, "diamond", "#008351", 4)
    links = []
    for fault in scene.faults:
        links.extend([fault.p_fault, fault.p_inspect, (None, None, None)])
    x, y, z = zip(*links) if links else ([], [], [])
    fig.add_trace(go.Scatter3d(
        name="拍照垂线", showlegend=True, x=x, y=y, z=z, mode="lines", hoverinfo="skip",
        line=dict(color="#234047", width=2, dash="dash"),
    ))
    markers("起降点", [scene.depot], ["Depot"], "square", "#8425ab", 7)
    fig.update_layout(
        template="plotly_white", font=dict(family="Microsoft YaHei, sans-serif", color="#20374b"),
        title=dict(text=f"山地光伏巡检  ·  {len(scene.panels)} 组阵列 / {len(scene.faults)} 个故障点",
                   x=.035, font_size=20),
        margin=dict(l=8, r=18, t=70, b=8), legend=dict(x=1, y=.94, itemsizing="constant"),
        scene=dict(aspectmode="data", camera=dict(eye=dict(x=.95, y=-1.55, z=1.25)),
                   xaxis_title="东向 / m", yaxis_title="北向 / m", zaxis_title="高程 / m"),
    )
    return fig


def save_html(scene, path):
    """内嵌 Plotly.js，浏览器可以直接离线打开。"""
    path = Path(path)
    path.parent.mkdir(parents=True, exist_ok=True)
    plot = build_figure(scene).to_html(full_html=False, include_plotlyjs=True,
                                       config=dict(displaylogo=False, responsive=True),
                                       div_id="mountain-pv")
    path.write_text(
        '<!doctype html><html lang="zh-CN"><head><meta charset="utf-8">'
        '<meta name="viewport" content="width=device-width,initial-scale=1">'
        '<title>山地光伏 巡检场景</title><style>html,body,body>div{height:100%;margin:0}</style>'
        f'</head><body>{plot}</body></html>', encoding="utf-8",
    )


def main():
    parser = argparse.ArgumentParser(description="生成山地光伏巡检模拟场景")
    parser.add_argument("--seed", type=int, default=42)
    parser.add_argument("--faults", type=int, default=60)
    parser.add_argument("--inspect-offset", type=float, default=12)
    parser.add_argument("--save", type=Path)
    parser.add_argument("--summary-json", type=Path)
    args = parser.parse_args()
    scene = build_scene(seed=args.seed, n_faults=args.faults, inspect_offset=args.inspect_offset)
    if args.summary_json:
        args.summary_json.parent.mkdir(parents=True, exist_ok=True)
        args.summary_json.write_text(json.dumps(scene.summary(), indent=2), encoding="utf-8")
    if args.save:
        save_html(scene, args.save)
    elif not args.summary_json:
        build_figure(scene).show()
    print(scene.summary()["counts"])


if __name__ == "__main__":
    main()
