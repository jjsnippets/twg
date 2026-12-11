"""Procedural glider geometry, quaternion orientation, and 2D tailfin close-up.

Model coordinates:
    nose: -X
    left wing: -Y
    top: +Z
"""

import math


IDENTITY = (
    (1.0, 0.0, 0.0),
    (0.0, 1.0, 0.0),
    (0.0, 0.0, 1.0),
)

DEFAULT_AXES = "-x,-y,-z"
VIEW_AZ_DEG = 20.0
VIEW_EL_DEG = 25.0
BACKGROUND = "#f2f4f8"


def matmul(a, b):
    return tuple(
        tuple(sum(a[i][k] * b[k][j] for k in range(3))
              for j in range(3))
        for i in range(3)
    )


def transpose(m):
    return tuple(tuple(m[j][i] for j in range(3)) for i in range(3))


def apply(m, p):
    return tuple(sum(m[i][j] * p[j] for j in range(3)) for i in range(3))


def sub(a, b):
    return tuple(a[i] - b[i] for i in range(3))


def cross(a, b):
    return (
        a[1] * b[2] - a[2] * b[1],
        a[2] * b[0] - a[0] * b[2],
        a[0] * b[1] - a[1] * b[0],
    )


def dot(a, b):
    return sum(x * y for x, y in zip(a, b))


def unit(v):
    length = math.sqrt(dot(v, v))
    if length < 1e-12:
        return None
    return tuple(x / length for x in v)


def determinant(m):
    return dot(m[0], cross(m[1], m[2]))


def axis_matrix(spec):
    """Rows define model X/Y/Z in terms of signed sensor components."""
    words = [part.strip().lower() for part in spec.split(",")]
    if len(words) != 3:
        raise ValueError("axes must contain three entries, e.g. -x,-y,-z")

    rows = []
    used = set()

    for word in words:
        if len(word) == 1:
            sign, axis = 1.0, word
        elif len(word) == 2 and word[0] in "+-":
            sign = -1.0 if word[0] == "-" else 1.0
            axis = word[1]
        else:
            raise ValueError("each axis must be x, y, z, +x, -x, etc.")

        if axis not in "xyz" or axis in used:
            raise ValueError("use each of x, y, z exactly once")

        used.add(axis)
        index = "xyz".index(axis)
        rows.append(tuple(sign if i == index else 0.0 for i in range(3)))

    return tuple(rows)


def quaternion_matrix(q, inverse=False):
    """Hamilton quaternion, scalar first; default is an active rotation."""
    if len(q) != 4 or not all(math.isfinite(value) for value in q):
        raise ValueError("invalid quaternion")

    length = math.sqrt(sum(value * value for value in q))
    if not 0.5 <= length <= 1.5:
        raise ValueError("invalid quaternion magnitude")

    w, x, y, z = (value / length for value in q)

    result = (
        (1 - 2 * (y * y + z * z),
         2 * (x * y - w * z),
         2 * (x * z + w * y)),
        (2 * (x * y + w * z),
         1 - 2 * (x * x + z * z),
         2 * (y * z - w * x)),
        (2 * (x * z - w * y),
         2 * (y * z + w * x),
         1 - 2 * (x * x + y * y)),
    )

    return transpose(result) if inverse else result


def relative_rotation(reference, current, mapping, inverse=False):
    """Express motion from the captured sensor reference in model axes."""
    r0 = quaternion_matrix(reference, inverse)
    r1 = quaternion_matrix(current, inverse)
    relative = matmul(transpose(r0), r1)
    return matmul(matmul(mapping, relative), transpose(mapping))


def view_matrix(azimuth=VIEW_AZ_DEG, elevation=VIEW_EL_DEG):
    azimuth = math.radians(azimuth)
    elevation = math.radians(elevation)
    ca, sa = math.cos(azimuth), math.sin(azimuth)
    ce, se = math.cos(elevation), math.sin(elevation)

    rz = ((ca, -sa, 0.0), (sa, ca, 0.0), (0.0, 0.0, 1.0))
    rx = ((1.0, 0.0, 0.0), (0.0, ce, -se), (0.0, se, ce))
    return matmul(rx, rz)


def rot_y(radians):
    c, s = math.cos(radians), math.sin(radians)
    return (
        (c, 0.0, s),
        (0.0, 1.0, 0.0),
        (-s, 0.0, c),
    )


def rgb(color):
    return tuple(int(color[i:i + 2], 16) for i in (1, 3, 5))


class Glider:
    """Simplified 3D glider matching the updated CAD with pitching tailfin."""

    def __init__(self, azimuth=VIEW_AZ_DEG, elevation=VIEW_EL_DEG):
        self.faces = []
        self.tail_faces = []
        self.view = view_matrix(azimuth, elevation)
        self.light = unit((-0.35, -0.6, 0.7))
        self.shift_x = 0.15
        self.tail_pivot = (1.16 - self.shift_x, 0.0, 0.0)
        self._build()

    def _face(self, target, vertices, color, inside):
        vertices = [
            (x - self.shift_x, y, z) for x, y, z in vertices
        ]
        inside = (
            inside[0] - self.shift_x, inside[1], inside[2]
        )

        for i in range(1, len(vertices) - 1):
            triangle = (vertices[0], vertices[i], vertices[i + 1])
            center = tuple(sum(p[k] for p in triangle) / 3.0
                           for k in range(3))
            normal = cross(sub(triangle[1], triangle[0]),
                           sub(triangle[2], triangle[0]))
            normal = unit(normal)

            if normal is None:
                continue

            if dot(normal, sub(center, inside)) < 0:
                normal = tuple(-value for value in normal)

            target.append((triangle, center, normal, rgb(color)))

    @staticmethod
    def _ring(x, radius, sides=12):
        return [
            (
                x,
                radius * math.cos(2 * math.pi * k / sides),
                radius * math.sin(2 * math.pi * k / sides),
            )
            for k in range(sides)
        ]

    def _tube(self, target, rings, color):
        for (x0, r0), (x1, r1) in zip(rings, rings[1:]):
            a, b = self._ring(x0, r0), self._ring(x1, r1)
            inside = ((x0 + x1) / 2, 0.0, 0.0)

            for k in range(len(a)):
                j = (k + 1) % len(a)
                self._face(target, (a[k], a[j], b[j], b[k]), color, inside)

    def _wings(self, target, x0, x1, y0, y1, top, bottom,
               thickness=0.022, strips=3):
        for sign in (-1, 1):
            for i in range(strips):
                ya = sign * (y0 + (y1 - y0) * i / strips)
                yb = sign * (y0 + (y1 - y0) * (i + 1) / strips)
                lo, hi = min(ya, yb), max(ya, yb)
                inside = ((x0 + x1) / 2, (lo + hi) / 2, 0.0)

                self._face(
                    target,
                    ((x0, lo, thickness), (x1, lo, thickness),
                     (x1, hi, thickness), (x0, hi, thickness)),
                    top, inside,
                )
                self._face(
                    target,
                    ((x0, lo, -thickness), (x0, hi, -thickness),
                     (x1, hi, -thickness), (x1, lo, -thickness)),
                    bottom, inside,
                )

                for xa in (x0, x1):
                    self._face(
                        target,
                        ((xa, lo, -thickness), (xa, hi, -thickness),
                         (xa, hi, thickness), (xa, lo, thickness)),
                        bottom, inside,
                    )

                if i == strips - 1:
                    outer = yb
                    self._face(
                        target,
                        ((x0, outer, -thickness),
                         (x1, outer, -thickness),
                         (x1, outer, thickness),
                         (x0, outer, thickness)),
                        bottom, inside,
                    )

    def _build(self):
        # Red nose dome
        dome = [(-1.02, 0.0)]
        for angle in (75, 55, 35, 15, 0):
            a = math.radians(angle)
            dome.append((-0.77 - 0.25 * math.sin(a),
                         0.25 * math.cos(a)))
        self._tube(self.faces, dome, "#d01e18")

        # Blue front ring, orange hull with middle blue ring, blue rear ring
        self._tube(self.faces, [(-0.77, 0.25), (-0.64, 0.25)], "#1b4cc4")
        self._tube(self.faces, [(-0.64, 0.25), (-0.28, 0.25)], "#c86414")
        self._tube(self.faces, [(-0.28, 0.25), (-0.17, 0.25)], "#1b4cc4")
        self._tube(self.faces, [(-0.17, 0.25), (0.20, 0.25)], "#c86414")
        self._tube(self.faces, [(0.20, 0.25), (0.34, 0.25)], "#1b4cc4")

        # Green tapering rear cone + tail hub
        self._tube(
            self.faces,
            [(0.34, 0.25), (0.52, 0.20), (0.78, 0.12),
             (1.06, 0.10), (1.24, 0.09), (1.30, 0.0)],
            "#78c828",
        )

        # Wide cyan main wings (darker teal underside for inversion cue)
        self._wings(self.faces, -0.56, 0.06, 0.24, 1.05,
                    "#18cfd0", "#0d8a8c", thickness=0.026, strips=3)

        # Pitching green tailfins (stored separately for local Y-axis pitch)
        self._wings(self.tail_faces, 1.05, 1.27, 0.09, 0.64,
                    "#78c828", "#4e8f16", thickness=0.018, strips=2)

    def _emit_faces(self, visible, face_list, matrix, pitch_m=None):
        px, py, pz = self.tail_pivot

        for triangle, center, normal, base in face_list:
            if pitch_m is not None:
                local_v = [
                    (p[0] - px, p[1] - py, p[2] - pz) for p in triangle
                ]
                pitched_v = [apply(pitch_m, p) for p in local_v]
                triangle = tuple(
                    (p[0] + px, p[1] + py, p[2] + pz) for p in pitched_v
                )
                lc = (center[0] - px, center[1] - py, center[2] - pz)
                pc = apply(pitch_m, lc)
                center = (pc[0] + px, pc[1] + py, pc[2] + pz)
                normal = apply(pitch_m, normal)

            normal_view = apply(matrix, normal)
            if normal_view[1] >= -1e-9:
                continue

            vertices = [apply(matrix, p) for p in triangle]
            depth = apply(matrix, center)[1]
            shade = 0.45 + 0.55 * max(0.0, dot(normal_view, self.light))
            color = "#%02x%02x%02x" % tuple(
                max(0, min(255, int(component * shade)))
                for component in base
            )
            visible.append((depth, vertices, color))

    def draw(self, canvas, x0, y0, width, height, rotation, tail_deg=0.0):
        matrix = matmul(self.view, rotation)
        scale = min(width / 3.4, height / 3.2)
        cx = x0 + width / 2.0
        cy = y0 + height / 2.0 + 0.04 * height
        visible = []

        self._emit_faces(visible, self.faces, matrix)
        pitch_m = rot_y(math.radians(-tail_deg))
        self._emit_faces(visible, self.tail_faces, matrix, pitch_m=pitch_m)

        visible.sort(key=lambda face: -face[0])

        for _, vertices, color in visible:
            points = []
            for x, _, z in vertices:
                points.extend((cx + x * scale, cy - z * scale))

            canvas.create_polygon(
                points, fill=color, outline=color, width=1
            )


def draw_tail_closeup(canvas, x0, y0, width, height,
                      real_deg, display_deg, demo_mode, scale):
    """2D side-profile close-up of the tailfin pivoting in place."""
    cx = x0 + width * 0.48
    cy = y0 + height * 0.52
    radius = min(width, height) * 0.34

    # Header
    canvas.create_text(
        x0 + 20, y0 + 18, anchor="nw",
        text="TAILFIN PITCH",
        fill="#263244", font=("Segoe UI", 16, "bold"),
    )
    mode_text = "DEMO SWEEP" if demo_mode else "MANUAL"
    mode_color = "#1b4cc4" if demo_mode else "#18723b"
    canvas.create_text(
        x0 + 20, y0 + 48, anchor="nw",
        text=mode_text,
        fill=mode_color, font=("Segoe UI", 11, "bold"),
    )

    # Subtle reference arc and neutral horizontal line
    canvas.create_line(
        cx - radius * 0.9, cy, cx + radius * 1.1, cy,
        fill="#cbd5e1", dash=(4, 4), width=1,
    )
    max_vis = 15.0 * scale
    canvas.create_arc(
        cx - radius, cy - radius, cx + radius, cy + radius,
        start=-max_vis, extent=2.0 * max_vis,
        style="arc", outline="#94a3b8", width=2,
    )

    # Rear green hull cone (left of pivot)
    cone_len = radius * 0.85
    cone_pts = [
        cx - cone_len, cy - radius * 0.36,
        cx - radius * 0.08, cy - radius * 0.14,
        cx - radius * 0.08, cy + radius * 0.14,
        cx - cone_len, cy + radius * 0.36,
    ]
    canvas.create_polygon(
        cone_pts, fill="#78c828", outline="#4e8f16", width=2
    )

    # Pivoting green tailfin airfoil (centered on pivot)
    rad = math.radians(display_deg)
    ca, sa = math.cos(rad), math.sin(rad)

    def rot2d(lx, ly):
        return (cx + lx * ca + ly * sa, cy - lx * sa + ly * ca)

    fin_local = [
        (-radius * 0.22, 0.0),
        (-radius * 0.05, -radius * 0.10),
        (radius * 0.85, -radius * 0.04),
        (radius * 0.95, 0.0),
        (radius * 0.85, radius * 0.04),
        (-radius * 0.05, radius * 0.10),
    ]
    fin_pts = []
    for lx, ly in fin_local:
        px, py = rot2d(lx, ly)
        fin_pts.extend((px, py))

    canvas.create_polygon(
        fin_pts, fill="#78c828", outline="#2f5e0c", width=2
    )

    # Pivot hub
    hub_r = max(5.0, radius * 0.06)
    canvas.create_oval(
        cx - hub_r, cy - hub_r, cx + hub_r, cy + hub_r,
        fill="#263244", outline="#ffffff", width=1,
    )

    # Numeric angle readout (always real commanded angle)
    canvas.create_text(
        x0 + width / 2.0, cy + radius * 0.85, anchor="n",
        text=f"{real_deg:+d}°",
        fill="#263244", font=("Segoe UI", 34, "bold"),
    )
    canvas.create_text(
        x0 + width / 2.0, cy + radius * 0.85 + 52, anchor="n",
        text=f"Range: -15° to +15°  ({scale:.1f}x visual)",
        fill="#596579", font=("Segoe UI", 10),
    )

    # Footer controls hint
    canvas.create_text(
        x0 + 20, y0 + height - 18, anchor="sw",
        text=", / . : -/+1°   r : 0°   d : demo",
        fill="#38465a", font=("Segoe UI", 10),
    )
