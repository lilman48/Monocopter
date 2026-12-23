"""Part builders. Each returns a CadQuery Workplane in assembly position.

Printed parts are modelled with their real walls so the mass model is honest.
Bought parts (motors, servos, battery, boards) are simple envelopes used for
fit checks, renders and the mass model.
"""

from __future__ import annotations

import math

import cadquery as cq

from dims import D, DIAG_ANGLES, VANE_ANGLES


# --------------------------------------------------------------------------- helpers
def revolve_profile(pts, spline_from: int | None = None) -> cq.Workplane:
    """Revolve a closed (r, z) profile 360 degrees about the z axis."""
    wp = cq.Workplane("XZ").moveTo(*pts[0])
    for p in pts[1:]:
        wp = wp.lineTo(*p)
    return wp.close().revolve(360, (0, 0, 0), (0, 1, 0))


def offset_polyline(pts, d):
    """Offset an open (r, z) polyline by d to its left (inward for a profile
    listed from the outer rim down to the tip)."""
    out = []
    n = len(pts)
    for i in range(n):
        a = pts[max(i - 1, 0)]
        b = pts[min(i + 1, n - 1)]
        tx, tz = b[0] - a[0], b[1] - a[1]
        L = math.hypot(tx, tz)
        nx, nz = -tz / L, tx / L
        out.append((pts[i][0] + d * nx, pts[i][1] + d * nz))
    return out


def arc_pts(cx, cz, r, a0, a1, n=24):
    return [
        (cx + r * math.cos(math.radians(a0 + (a1 - a0) * k / n)),
         cz + r * math.sin(math.radians(a0 + (a1 - a0) * k / n)))
        for k in range(n + 1)
    ]


def rot(wp: cq.Workplane, deg: float) -> cq.Workplane:
    return wp.rotate((0, 0, 0), (0, 0, 1), deg)


def polar(r, deg):
    a = math.radians(deg)
    return r * math.cos(a), r * math.sin(a)


# --------------------------------------------------------------------------- duct
def _ring_rib(z: float) -> cq.Workplane:
    """Outer hoop ring with a 45 deg underside, so it prints without support."""
    d = D
    ro = d.duct_ro
    prof = [(ro - 0.5, z - d.rib_t - 0.5), (ro + d.rib_t, z), (ro + d.rib_t, z + d.rib_h),
            (ro - 0.5, z + d.rib_h)]
    return revolve_profile(prof)


def _chamfered_pad(r_in, r_out, zc, h, w):
    """Radial pad on the duct's outside, underside chamfered at 45 deg."""
    depth = r_out - r_in
    prof = [(r_in, zc - h / 2 - depth), (r_out, zc - h / 2), (r_out, zc + h / 2), (r_in, zc + h / 2)]
    return cq.Workplane("XZ").polyline(prof).close().extrude(w / 2, both=True)


def _duct_ear() -> cq.Workplane:
    """Fin on the duct's outside that a pylon foot bolts to (on +x)."""
    d = D
    ro = d.duct_ro
    prof = [(ro - 0.5, 146.0), (92.0, 172.0), (92.0, d.z_cyl_top - 3.0), (ro - 0.5, d.z_cyl_top - 3.0)]
    ear = cq.Workplane("XZ").polyline(prof).close().extrude(d.ear_t / 2, both=True)
    return ear.cut(cq.Workplane("XZ").center(*PYLON_FOOT).circle(1.6).extrude(10, both=True))


def duct() -> cq.Workplane:
    d = D
    ri, ro, lr = d.duct_r, d.duct_ro, d.lip_r
    # Wall + inlet lip. The flow side is a 12 mm quarter round; the outside is
    # a 45 deg chamfer, so the lip prints upright without supports.
    inner_arc = arc_pts(ri + lr, d.z_cyl_top, lr, 90, 180)
    z_ch = d.z_cyl_top + 1.6
    top = (ri + lr, d.z_lip_top - 0.6)
    prof = [(ri, d.z_exit), (ro, d.z_exit), (ro, z_ch), top] + inner_arc
    body = revolve_profile(prof)

    for z in d.rib_z:
        body = body.union(_ring_rib(z))
    # Exit ring (protects the vane trailing edges; first layer on the bed).
    body = body.union(cq.Workplane("XY").workplane(offset=d.z_exit)
                      .circle(ro + 1.5).circle(ri).extrude(4))

    for ang in VANE_ANGLES:
        body = body.union(rot(servo_cradle(), ang))
        port = (cq.Workplane("YZ").workplane(offset=ri - 3)
                .center(0, d.z_vane_hinge).circle(d.vane_port_d / 2).extrude(10))
        body = body.cut(rot(port, ang))

    z_strut = d.z_hub_low + (d.z_hub_high - d.hub_plate_t - d.z_hub_low) / 2
    for ang in DIAG_ANGLES:
        pads = _duct_ear()
        for zc in (d.z_leg_bot_attach + 6, d.z_leg_top - 6):
            pads = pads.union(_chamfered_pad(ro - 1, ro + 3, zc, 12, 14))
        body = body.union(rot(pads, ang))
        # Through holes: strut screw, two leg screws (screw heads sit inside the bore).
        for z in (z_strut, d.z_leg_bot_attach + 6, d.z_leg_top - 6):
            h = (cq.Workplane("YZ").workplane(offset=ri - 2).center(0, z)
                 .circle(1.6).extrude(12))
            body = body.cut(rot(h, ang))
    # Wire slots above struts 1-3: battery + (strut 1), battery - (strut 3),
    # ESC signal (strut 2).
    for ang, w, h in ((45, 7, 5), (225, 7, 5), (135, 5, 4)):
        slot = (cq.Workplane("YZ").workplane(offset=ri - 2)
                .center(0, d.z_hub_high - d.hub_plate_t + 2.5).rect(w, h).extrude(12))
        body = body.cut(rot(slot, ang))
    bore = cq.Workplane("XY").workplane(offset=d.z_exit - 1).circle(ri).extrude(
        d.z_cyl_top - d.z_exit + 1)
    return body.cut(bore)


def servo_cradle() -> cq.Workplane:
    """Frame on the duct's outside that holds one servo on vane 1's axis (+x),
    shaft pointing radially inward. A vertical frame plate takes the servo's
    tabs; two cheeks tie it to the wall. Everything stands on the bed or is a
    short bridge, so it prints with the duct, upright, without supports."""
    d = D
    zc = d.z_vane_hinge + (d.servo_l / 2 - d.servo_shaft_from_end)
    tab_r = d.servo_r0 + 6.0       # tab underside (CONFIRM for your servo)
    frame_t = 4.0
    half_w = 12.5                  # horn arms trimmed to 8 mm swing clear at +/-25 deg
    z0, z1 = d.z_exit, zc + d.servo_tab_span / 2 + 2.0
    zf = zc - d.servo_tab_span / 2 - 2.0  # frame bottom: a short bridge between the cheeks
    frame = (cq.Workplane("XY").box(frame_t, 2 * half_w, z1 - zf, centered=(False, True, False))
             .translate((tab_r - frame_t, 0, zf)))
    cut = (cq.Workplane("XY").box(frame_t + 2, d.servo_w + 0.6, d.servo_l + 0.6)
           .translate((tab_r - frame_t / 2, 0, zc)))
    frame = frame.cut(cut)
    hole_dz = d.servo_tab_span / 2 - 2.5  # CONFIRM tab hole spacing
    for s in (+1, -1):
        frame = frame.cut(cq.Workplane("YZ").workplane(offset=tab_r - frame_t - 1)
                          .center(0, zc + s * hole_dz).circle(0.9).extrude(frame_t + 2))
    cheeks = cq.Workplane("XY")
    for s in (+1, -1):
        x_wall = math.sqrt(d.duct_r ** 2 - half_w ** 2) - 0.5  # reaches into the wall;
        cheeks = cheeks.union(                                    # duct() re-cuts the bore
            cq.Workplane("XY").box(tab_r - x_wall, 1.6, z1 - z0, centered=(False, True, False))
            .translate((x_wall, s * (half_w - 0.8), z0)))
    return frame.union(cheeks)


# --------------------------------------------------------------------------- motor hub
def _hub_plate(z0: float, wire_angle: float) -> cq.Workplane:
    d = D
    t = d.hub_plate_t
    plate = cq.Workplane("XY").workplane(offset=z0).circle(d.hub_d / 2).extrude(t)
    cuts = cq.Workplane("XY").workplane(offset=z0 - 1).circle(4.5).extrude(t + 2)
    for sx in (-1, 1):
        for sy in (-1, 1):
            cuts = cuts.union(cq.Workplane("XY").workplane(offset=z0 - 1)
                              .center(sx * d.motor_holes / 2, sy * d.motor_holes / 2)
                              .circle(1.6).extrude(t + 2))
    wx, wy = polar(20.0, wire_angle)
    cuts = cuts.union(cq.Workplane("XY").workplane(offset=z0 - 1).center(wx, wy)
                      .slot2D(8, 4.5, wire_angle + 90).extrude(t + 2))
    return plate.cut(cuts)


def motor_hub() -> cq.Workplane:
    """Lower half of the hub: lower motor plate, four pillars, four struts to
    the duct wall. The upper plate (motor_hub_top) screws on after the ESC is
    in, so the 35 mm ESC board can actually be installed."""
    d = D
    t = d.hub_plate_t
    z_top = d.z_hub_high - t                 # pillar and strut tops
    h = z_top - d.z_hub_low
    hub = _hub_plate(d.z_hub_low, 0.0)
    for ang in VANE_ANGLES:  # ESC standoff holes, 20x20 pattern turned 45 deg
        x, y = polar(d.esc_holes / math.sqrt(2), ang)
        hub = hub.cut(cq.Workplane("XY").workplane(offset=d.z_hub_low - 1)
                      .center(x, y).circle(1.1).extrude(t + 2))
    for ang in DIAG_ANGLES:
        px, py = polar(d.hub_pillar_r, ang)
        pillar = (cq.Workplane("XY").workplane(offset=d.z_hub_low).center(px, py)
                  .circle(d.hub_pillar_d / 2).extrude(h))
        pillar = pillar.cut(cq.Workplane("XY").workplane(offset=z_top - 8).center(px, py)
                            .circle(1.1).extrude(9))  # M2.5 self-tapping pilot
        hub = hub.union(pillar)
        r_start = d.hub_pillar_r
        r_pad = d.duct_r - 8.0
        strut = (cq.Workplane("XZ").center((r_start + r_pad) / 2 + 0.5, d.z_hub_low + h / 2)
                 .rect(r_pad - r_start + 1, h).extrude(d.strut_t / 2, both=True))
        strut = strut.edges("|X").fillet(1.8)
        pad = (cq.Workplane("XY").box(8, 12, h, centered=(False, True, False))
               .translate((r_pad, 0, d.z_hub_low)))
        insert = (cq.Workplane("YZ").workplane(offset=d.duct_r - 7)
                  .center(0, d.z_hub_low + h / 2).circle(2.0).extrude(7.5))  # M3 heat-set insert
        tie = (cq.Workplane("XZ").center(45.0, d.z_hub_low + h / 2).rect(1.8, 3.2)
               .extrude(5, both=True))  # zip-tie slot for the wires along the strut
        hub = hub.union(rot(strut.union(pad).cut(insert).cut(tie), ang))
    return hub


def motor_hub_top() -> cq.Workplane:
    d = D
    z0 = d.z_hub_high - d.hub_plate_t
    top = _hub_plate(z0, 180.0)
    for ang in DIAG_ANGLES:
        px, py = polar(d.hub_pillar_r, ang)
        top = top.cut(cq.Workplane("XY").workplane(offset=z0 - 1).center(px, py)
                      .circle(1.4).extrude(d.hub_plate_t + 2))
    return top


# --------------------------------------------------------------------------- vanes
def naca0012(chord, n=40):
    up, lo = [], []
    for k in range(n + 1):
        b = math.pi * k / n
        x = (1 - math.cos(b)) / 2
        yt = 5 * 0.12 * (0.2969 * math.sqrt(x) - 0.1260 * x - 0.3516 * x**2
                         + 0.2843 * x**3 - 0.1036 * x**4)
        up.append((x * chord, max(yt * chord, 0.25)))
        lo.append((x * chord, -max(yt * chord, 0.25)))
    return up + lo[::-1][1:-1]


def vane(angle_deg: float = 0.0, deflect_deg: float = 0.0) -> cq.Workplane:
    """One thrust vane on +x, then turned to its station. Chord vertical,
    leading edge up, hinge axis radial at quarter chord. The root stub turns in
    the wall port; the servo's double-arm horn screws to its outer face with
    two screws driven from inside the duct, beside the blade."""
    d = D
    zh = d.z_vane_hinge
    pts = [(yt, zh + d.vane_hinge_frac * d.vane_chord - x) for x, yt in naca0012(d.vane_chord)]
    blade = (cq.Workplane("YZ").workplane(offset=d.vane_r_in)
             .polyline(pts).close().extrude(d.vane_span))
    r_stub0 = d.vane_r_out - 1.0
    face_x = d.duct_ro + d.vane_stub_out
    stub = (cq.Workplane("YZ").workplane(offset=r_stub0).center(0, zh)
            .circle(d.vane_stub_d / 2).extrude(face_x - r_stub0))
    # 45 deg cone from the blade into the stub: prints standing on the inner tip.
    cone_len = d.vane_stub_d / 2 - 1.5
    cone = cq.Workplane(obj=cq.Solid.makeCone(
        1.5, d.vane_stub_d / 2, cone_len,
        pnt=cq.Vector(r_stub0 - cone_len, 0, zh), dir=cq.Vector(1, 0, 0)))
    v = blade.union(stub).union(cone)
    for s in (+1, -1):
        y = s * d.horn_hole_y
        v = v.cut(cq.Workplane("YZ").workplane(offset=r_stub0 - 1).center(y, zh)
                  .circle(1.1).extrude(face_x - r_stub0 + 2))       # M2 clearance
        v = v.cut(cq.Workplane("YZ").workplane(offset=r_stub0 - 1).center(y, zh)
                  .circle(2.1).extrude(3.5))                       # screw-head counterbore
    v = v.cut(cq.Workplane("YZ").workplane(offset=face_x - 3).center(0, zh)
              .circle(3.25).extrude(4))                            # horn screw head
    v = v.cut(cq.Workplane("YZ").workplane(offset=face_x - 1).center(0, zh)
              .rect(d.vane_stub_d + 2, 5.2).extrude(2))            # horn keyway, along y
    if deflect_deg:
        v = v.rotate((0, 0, zh), (1, 0, zh), deflect_deg)
    return rot(v, angle_deg)


# --------------------------------------------------------------------------- legs
def _leg_pts():
    d = D
    r0 = d.duct_ro + 6.0
    return [(r0, d.z_leg_top - 2), (r0 + 22, d.z_leg_top - 20), (d.foot_r - 10, 20),
            (d.foot_r, 7)]


def _leg_edge():
    return cq.Workplane("XZ").spline(_leg_pts(), includeCurrent=False).val()


def bracket_hole_pts():
    """Two points on leg 1's centre line, beside the sensor platform."""
    e = _leg_edge()
    out = []
    for z_want in (D.z_sensor + 26.0, D.z_sensor + 9.0):
        best = min((abs(e.positionAt(t / 400).z - z_want), t / 400) for t in range(401))
        p = e.positionAt(best[1])
        out.append((p.x, p.z))
    return out


def leg(angle_deg: float) -> cq.Workplane:
    """Swept landing leg. Every feature is leg_w wide, so it prints flat on its
    side. Two M3 heat-set inserts take screws from inside the duct."""
    d = D
    pts = _leg_pts()
    path = cq.Workplane("XZ").spline(pts, includeCurrent=False)
    leg_solid = (cq.Workplane(cq.Plane(origin=(pts[0][0], 0, pts[0][1]), xDir=(0, 1, 0),
                                       normal=_tangent(pts[0], pts[1])))
                 .rect(d.leg_w, d.leg_t).sweep(path, transition="round"))
    plate = (cq.Workplane("XY").box(6, d.leg_w, d.z_leg_top - d.z_leg_bot_attach,
                                    centered=(False, True, False))
             .translate((d.duct_ro + 3, 0, d.z_leg_bot_attach)))
    r0 = d.duct_ro + 6
    b0 = (r0, d.z_leg_bot_attach + 4)
    b1 = (r0 + 30, d.z_leg_bot_attach - 14)
    brace_path = cq.Workplane("XZ").spline([b0, b1, (d.foot_r - 38, 30)], includeCurrent=False)
    brace = (cq.Workplane(cq.Plane(origin=(b0[0], 0, b0[1]), xDir=(0, 1, 0),
                                   normal=_tangent(b0, b1)))
             .rect(d.leg_w, 5).sweep(brace_path, transition="round"))
    foot = (cq.Workplane("XZ").center(d.foot_r, 6.5).circle(6.5)
            .extrude(d.leg_w / 2, both=True))
    out = leg_solid.union(plate).union(brace).union(foot)
    for z in (d.z_leg_bot_attach + 6, d.z_leg_top - 6):
        out = out.cut(cq.Workplane("YZ").workplane(offset=d.duct_ro + 3 - 0.01).center(0, z)
                      .circle(2.0).extrude(5.5))            # M3 heat-set insert
    for px, pz in bracket_hole_pts():
        out = out.cut(cq.Workplane("XZ").center(px, pz).circle(1.6)
                      .extrude(d.leg_w, both=True))         # sensor-bracket bolts
    return rot(out, angle_deg)


def _tangent(a, b):
    tx, tz = b[0] - a[0], b[1] - a[1]
    L = math.hypot(tx, tz)
    return (tx / L, 0, tz / L)


def sensor_bracket(angle_deg: float = 45.0) -> cq.Workplane:
    """Bolts to the side of leg 1 (two M3 bolts through the leg). Its platform
    holds the VL53L1X and PMW3901 looking straight down, beside the leg and
    outside the jet. Prints with the back plate on the bed."""
    d = D
    y0 = d.leg_w / 2
    holes = bracket_hole_pts()
    x0, x1 = d.sensor_r - 17, d.sensor_r + 17
    outline = [(x0, d.z_sensor), (x1, d.z_sensor), (x1, d.z_sensor + 8)]
    for px, pz in holes:
        outline += [(px + 6, pz - 3), (px + 6, pz + 6), (px - 6, pz + 6), (px - 6, pz - 3)]
    outline += [(x0, d.z_sensor + 8)]
    hull = _convex_hull(outline)
    back = (cq.Workplane("XZ", origin=(0, y0 + 1.5, 0)).polyline(hull).close()
            .extrude(1.5, both=True))
    for px, pz in holes:
        back = back.cut(cq.Workplane("XZ").center(px, pz).circle(1.6).extrude(20, both=True))
    plat = (cq.Workplane("XY").box(x1 - x0, 24, 3, centered=(True, False, False))
            .translate((d.sensor_r, y0, d.z_sensor)))
    yc = y0 + 12
    for dx, w, h in ((-8, 10, 8), (8, 8, 8)):  # VL53L1X window, PMW3901 lens window
        plat = plat.cut(cq.Workplane("XY").box(w, h, 10).translate((d.sensor_r + dx, yc, d.z_sensor)))
    for dx in (-15, -1, 1, 15):  # M2 board screws (CONFIRM board hole spacing)
        for dy in (-6, 6):
            plat = plat.cut(cq.Workplane("XY").workplane(offset=d.z_sensor - 1)
                            .center(d.sensor_r + dx, yc + dy).circle(0.9).extrude(5))
    return rot(back.union(plat), angle_deg)


def _convex_hull(pts):
    pts = sorted(set(pts))
    if len(pts) <= 2:
        return pts

    def cross(o, a, b):
        return (a[0] - o[0]) * (b[1] - o[1]) - (a[1] - o[1]) * (b[0] - o[0])

    lower, upper = [], []
    for p in pts:
        while len(lower) >= 2 and cross(lower[-2], lower[-1], p) <= 0:
            lower.pop()
        lower.append(p)
    for p in reversed(pts):
        while len(upper) >= 2 and cross(upper[-2], upper[-1], p) <= 0:
            upper.pop()
        upper.append(p)
    return lower[:-1] + upper[:-1]


# --------------------------------------------------------------------------- pylons
# Bolt holes (r, z) on +x: foot on the duct ear, head on the pod ear.
PYLON_FOOT = (88.0, 179.0)
PYLON_HEAD = (73.5, D.z_pod_shell_bot + 6.0)
PYLON_Y = D.ear_t / 2 + D.pylon_t / 2  # the bar sits beside the ears


def pylon(angle_deg: float) -> cq.Workplane:
    """Flat bar between the duct ear and the pod ear, one M3 bolt + nyloc nut
    at each end. Prints flat on its side."""
    d = D
    (ax, az), (bx, bz) = PYLON_FOOT, PYLON_HEAD
    L = math.hypot(bx - ax, bz - az)
    ang = math.degrees(math.atan2(bz - az, bx - ax))
    wp = cq.Workplane("XZ", origin=(0, PYLON_Y, 0))
    bar = (wp.center((ax + bx) / 2, (az + bz) / 2).slot2D(L + d.pylon_w, d.pylon_w, ang)
           .extrude(d.pylon_t / 2, both=True))
    for px, pz in (PYLON_FOOT, PYLON_HEAD):
        bar = bar.cut(cq.Workplane("XZ", origin=(0, PYLON_Y, 0)).center(px, pz).circle(1.6)
                      .extrude(d.pylon_t, both=True))
    return rot(bar, angle_deg)


# --------------------------------------------------------------------------- pod
def _dome_pts(a, b, n=30, flat_r=0.0, min_slope_deg=35.0):
    """Elliptical shoulder (a x b) that turns into a straight cone where the
    surface gets flatter than min_slope_deg, ending at the flat cap of radius
    flat_r. Keeps every overhang within 55 deg of vertical for printing."""
    pts = []
    k = math.tan(math.radians(min_slope_deg))
    t_switch = math.atan((b / a) / k)  # where |dz/dr| = (b/a) cot t falls to k
    for i in range(n + 1):
        t = t_switch * i / n
        pts.append((a * math.cos(t), b * math.sin(t)))
    r1, z1 = pts[-1]
    m = max(2, int((r1 - flat_r) / 3))
    for i in range(1, m + 1):
        r = r1 - (r1 - flat_r) * i / m
        pts.append((r, z1 + (r1 - r) * k))
    return pts


SHELL_WALL = 1.2


def pod_dome() -> cq.Workplane:
    d = D
    z0 = d.z_pod_shell_top
    a, b, w = d.pod_r, d.pod_dome_h, d.pod_wall
    boss_r = d.tether_boss_d / 2
    outer = _dome_pts(a, b, flat_r=boss_r)
    z_flat = outer[-1][1]
    zcap = z_flat - 3.0
    solid = revolve_profile([(0, z0)] + [(r, z0 + z) for r, z in outer] + [(0, z0 + z_flat)])
    inner = []
    for r, z in _dome_pts(a - w, b - w, flat_r=0.0):
        if z >= zcap:
            break
        inner.append((r, z))
    cav = revolve_profile([(0, z0 - 1), (a - w, z0 - 1)] + [(r, z0 + z) for r, z in inner]
                          + [(inner[-1][0] - (zcap - inner[-1][1]) / math.tan(math.radians(35)),
                              z0 + zcap), (0, z0 + zcap)])
    dome = solid.cut(cav)
    dome = dome.union(cq.Workplane("XY").workplane(offset=z0 + z_flat)
                      .circle(boss_r).circle(boss_r - 2).extrude(3))
    dome = dome.union(cq.Workplane("XY").workplane(offset=z0 + z_flat - 3)
                      .circle(boss_r).extrude(3))
    dome = dome.cut(cq.Workplane("XY").workplane(offset=z0 + z_flat - 5)
                    .circle(d.tether_hole_d / 2).extrude(12))
    return dome  # sits on the shell rim, located by the shell's spigot


def _shell_ear() -> cq.Workplane:
    d = D
    r, z0 = d.pod_r, d.z_pod_shell_bot
    prof = [(r - 0.5, z0), (78.0, z0), (78.0, z0 + 12.0), (r - 0.5, z0 + 30.0)]
    ear = cq.Workplane("XZ").polyline(prof).close().extrude(d.ear_t / 2, both=True)
    return ear.cut(cq.Workplane("XZ").center(*PYLON_HEAD).circle(1.6).extrude(10, both=True))


CORE_SCREW_R = 53.5
SPIGOT_R = (57.3, 58.4)  # inside the shell top; the core plate (r 56.7) passes through it


def pod_shell() -> cq.Workplane:
    """Adam's dark middle shell: the structural ring between the pylons and
    the core plate. Prints upright with no supports."""
    d = D
    r, w = d.pod_r, SHELL_WALL
    z0, z1 = d.z_pod_shell_bot, d.z_pod_shell_top
    zl = d.z_core_plate
    shell = cq.Workplane("XY").workplane(offset=z0).circle(r).circle(r - w).extrude(z1 - z0)
    # Ledge for the core plate, 45 deg underside.
    ledge_in = r - 5.0
    shell = shell.union(revolve_profile([(r - w / 2, zl - 3 - ((r - w) - ledge_in) - 0.5),
                                         (r - w / 2, zl), (ledge_in, zl), (ledge_in, zl - 3)]))
    # Top ledge + spigot that locates the dome (the dome then prints flat on its rim).
    sp_in, sp_out = SPIGOT_R
    shell = shell.union(revolve_profile([(r - w / 2, z1 - 3 - ((r - w / 2) - sp_in)), (r - w / 2, z1),
                                         (sp_in, z1), (sp_in, z1 - 3)]))
    shell = shell.union(cq.Workplane("XY").workplane(offset=z1 - 1).circle(sp_out).circle(sp_in)
                        .extrude(5))
    for ang in DIAG_ANGLES:
        bx, by = polar(CORE_SCREW_R, ang)
        boss = (cq.Workplane("XY").workplane(offset=zl - 10).center(bx, by).circle(4.0)
                .extrude(10))
        web = (cq.Workplane("XY").box(r - CORE_SCREW_R, 8, 10, centered=(False, True, False))
               .translate((CORE_SCREW_R, 0, zl - 10)))
        cone = cq.Workplane(obj=cq.Solid.makeCone(0.5, 4.0, 4.0, pnt=cq.Vector(bx, by, zl - 14),
                                                  dir=cq.Vector(0, 0, 1)))
        gusset = (cq.Workplane("XZ").polyline([(CORE_SCREW_R, zl - 10), (r - w / 2, zl - 10),
                                               (r - w / 2, zl - 10 - (r - w - CORE_SCREW_R) - 1)])
                  .close().extrude(4, both=True))
        boss = boss.union(cone).union(rot(web.union(gusset), ang))
        boss = boss.cut(cq.Workplane("XY").workplane(offset=zl - 9).center(bx, by)
                        .circle(2.0).extrude(10))  # M3 heat-set insert
        shell = shell.union(boss)
        shell = shell.union(rot(_shell_ear(), ang))
    # Tail-fairing attachment: 3 thumb-screw bosses at the bottom edge.
    for ang in (0, 120, 240):
        bx, by = polar(r - 4.0, ang + 15)
        boss = cq.Workplane("XY").workplane(offset=z0).center(bx, by).circle(3.5).extrude(8)
        boss = boss.cut(cq.Workplane("XY").workplane(offset=z0 - 1).center(bx, by)
                        .circle(2.0).extrude(8))
        shell = shell.union(boss)
    return shell.cut(cq.Workplane("XY").workplane(offset=z0 - 1).circle(r + 20).circle(r)
                     .extrude(0.5))


def _tail_outer():
    d = D
    r = d.pod_r
    zb, zt = d.z_pod_band_bot, d.z_pod_tip
    L = zb - zt
    pts = []
    n = 30
    for k in range(n + 1):
        s = k / n
        z = zb - L * s
        rr = r * (1 - s ** 1.25)  # slope <= 1.25 r/L: inner face stays within 55 deg
        pts.append((rr, z))
    pts[-1] = (0.0, zt)
    return pts


def pod_bowl() -> cq.Workplane:
    d = D
    r, w = d.pod_r, d.pod_wall
    zb = d.z_pod_band_bot
    zt = d.z_pod_shell_bot
    outer = [(r, zt)] + _tail_outer()
    inner = offset_polyline(_tail_outer(), -w)
    inner = [p for p in inner if p[0] > 1.0]
    inner[-1] = (0.0, inner[-1][1] + 0.5)
    prof = outer + list(reversed(inner)) + [(r - w, zb), (r - w, zt)]
    bowl = revolve_profile(prof)
    for ang in (0, 120, 240):
        bx, by = polar(r - 4.0, ang + 15)
        tab = (cq.Workplane("XY").workplane(offset=zt - 3).center(bx, by).rect(9, 9).extrude(3))
        tab = tab.cut(cq.Workplane("XY").workplane(offset=zt - 4).center(bx, by)
                      .circle(1.7).extrude(5))
        bowl = bowl.union(tab)
    for k in range(6):
        x, y = polar(22, 60 * k)
        bowl = bowl.cut(cq.Workplane("XY").workplane(offset=zb - 30).center(x, y)
                        .circle(2.5).extrude(14))
    return bowl


BOX_SCREWS = [(-32.5, 0.0), (32.5, 0.0)]
IMU_HOLES = [(sx * 10.15, sy * 6.35) for sx in (-1, 1) for sy in (-1, 1)]  # CONFIRM


def core_plate() -> cq.Workplane:
    """Core plate + battery cage, one print (upside down: plate on the bed).
    The battery slides in from below and is held by a strap through the two
    slots; stop tabs keep it off the IMU, which hangs under the plate on the axis."""
    d = D
    z0, t = d.z_core_plate, d.core_plate_t
    p = cq.Workplane("XY").workplane(offset=z0).circle(d.core_plate_d / 2).extrude(t)
    cuts = cq.Workplane("XY")
    for ang in DIAG_ANGLES:
        x, y = polar(CORE_SCREW_R, ang)
        cuts = cuts.union(cq.Workplane("XY").workplane(offset=z0 - 1).center(x, y)
                          .circle(1.7).extrude(t + 2))
        x, y = polar(36, ang)
        cuts = cuts.union(cq.Workplane("XY").workplane(offset=z0 - 1).center(x, y)
                          .circle(6).extrude(t + 2))
    for ang in VANE_ANGLES:  # strap slots (+/-x) and wire pass-throughs (+/-y)
        x, y = polar(43, ang)
        cuts = cuts.union(cq.Workplane("XY").workplane(offset=z0 - 1).center(x, y)
                          .slot2D(26, 12, ang + 90).extrude(t + 2))
    for x, y in BOX_SCREWS + IMU_HOLES:
        cuts = cuts.union(cq.Workplane("XY").workplane(offset=z0 - 1).center(x, y)
                          .circle(1.7 if (x, y) in BOX_SCREWS else 1.1).extrude(t + 2))
    p = p.cut(cuts)
    bw = d.battery[0] / 2 + 1.5
    cage_bot = d.z_cage_bot
    for sx in (-1, 1):
        for sy in (-1, 1):
            cx = sx * (bw + d.cage_rail / 2 - 1.5)
            cy = sy * (bw + d.cage_rail / 2 - 1.5)
            rail = (cq.Workplane("XY").workplane(offset=cage_bot).center(cx, cy)
                    .rect(d.cage_rail, d.cage_rail).extrude(z0 - cage_bot))
            notch = (cq.Workplane("XY").workplane(offset=cage_bot - 1)
                     .center(sx * (bw + d.cage_rail / 2), sy * (bw + d.cage_rail / 2))
                     .rect(d.cage_rail - 1.6, d.cage_rail - 1.6).extrude(z0 - cage_bot + 2))
            stop = (cq.Workplane("XY").workplane(offset=d.z_battery_top)
                    .center(sx * (bw - 1.0), sy * (bw - 1.0)).rect(4, 4).extrude(z0 - d.z_battery_top))
            p = p.union(rail.cut(notch)).union(stop)
    return p


def avionics_box() -> cq.Workplane:
    """Open-top box on the core plate: Teensy 4.1 on one side, receiver and
    BEC on the other, and a solid centre column whose M5 heat-set insert takes
    the tether eye bolt (which also clamps the dome on)."""
    d = D
    L, W, H = d.avionics_box
    z0 = d.z_core_plate + d.core_plate_t
    box = (cq.Workplane("XY").workplane(offset=z0).rect(L, W).extrude(H)
           .faces(">Z").shell(-1.2))
    box = box.edges("|Z").fillet(3)
    box = box.union(cq.Workplane("XY").workplane(offset=z0).circle(6).extrude(H))
    box = box.cut(cq.Workplane("XY").workplane(offset=z0 + H - 9).circle(3.2).extrude(10))
    for x, y in BOX_SCREWS:
        box = box.cut(cq.Workplane("XY").workplane(offset=z0 - 1).center(x, y).circle(1.7)
                      .extrude(4))
    for sx in (-1, 1):  # USB (one end) and microSD (other end) of the Teensy
        box = box.cut(cq.Workplane("YZ").workplane(offset=sx * L / 2 - 3)
                      .center(-18, z0 + 9).rect(14, 9).extrude(6))
    return box


# --------------------------------------------------------------------------- bought parts
def motor(upper: bool) -> cq.Workplane:
    d = D
    if upper:
        z0 = d.z_hub_high
        m = cq.Workplane("XY").workplane(offset=z0).circle(d.motor_d / 2).extrude(d.motor_h)
        m = m.union(cq.Workplane("XY").workplane(offset=z0 + d.motor_h).circle(2.5).extrude(12))
    else:
        z0 = d.z_hub_low
        m = cq.Workplane("XY").workplane(offset=z0 - d.motor_h).circle(d.motor_d / 2).extrude(d.motor_h)
        m = m.union(cq.Workplane("XY").workplane(offset=z0 - d.motor_h - 12).circle(2.5).extrude(12))
    return m


def prop(upper: bool) -> cq.Workplane:
    d = D
    z = d.z_prop_high if upper else d.z_prop_low
    hub = cq.Workplane("XY").workplane(offset=z - 3).circle(6.5).extrude(6)
    blades = cq.Workplane("XY")
    pitch = 22 if upper else -22
    for k in range(3):
        bl = (cq.Workplane("XY").box(d.prop_d / 2 - 5, 13, 1.4, centered=(False, True, True))
              .edges("|Z").fillet(0.6)
              .rotate((0, 0, 0), (1, 0, 0), pitch).translate((4, 0, z)))
        blades = blades.union(rot(bl, 120 * k + (0 if upper else 60)))
    return hub.union(blades)


def servo(angle_deg: float) -> cq.Workplane:
    d = D
    zc = d.z_vane_hinge + (d.servo_l / 2 - d.servo_shaft_from_end)
    r0 = d.servo_r0
    body = (cq.Workplane("XY").box(d.servo_h, d.servo_w, d.servo_l, centered=(False, True, True))
            .translate((r0, 0, zc)))
    tabs = (cq.Workplane("XY").box(2, d.servo_w, d.servo_tab_span, centered=(False, True, True))
            .translate((r0 + 6, 0, zc)))
    spline = (cq.Workplane("YZ").workplane(offset=r0 - 4).center(0, d.z_vane_hinge)
              .circle(2.5).extrude(4))
    horn = (cq.Workplane("YZ").workplane(offset=d.duct_ro + d.vane_stub_out)
            .center(0, d.z_vane_hinge).circle(7).extrude(2))
    return rot(body.union(tabs).union(spline).union(horn), angle_deg)


def esc() -> cq.Workplane:
    d = D
    return (cq.Workplane("XY").workplane(offset=d.z_hub_low + d.hub_plate_t + 3)
            .rect(35, 35).extrude(5.5).rotate((0, 0, 0), (0, 0, 1), 45))


def battery() -> cq.Workplane:
    d = D
    w, dd, L = d.battery
    z1 = d.z_battery_top
    return cq.Workplane("XY").workplane(offset=z1 - L).rect(w, dd).extrude(L)


def teensy() -> cq.Workplane:
    d = D
    z0 = d.z_core_plate + d.core_plate_t + 5
    return cq.Workplane("XY").workplane(offset=z0).center(0, -18).rect(61, 18).extrude(4)


def receiver_bec() -> cq.Workplane:
    d = D
    z0 = d.z_core_plate + d.core_plate_t + 4
    rx = cq.Workplane("XY").workplane(offset=z0).center(-16, 18).rect(20, 14).extrude(6)
    bec = cq.Workplane("XY").workplane(offset=z0).center(18, 18).rect(26, 16).extrude(8)
    return rx.union(bec)


def imu_board() -> cq.Workplane:
    """BNO085 breakout under the core plate, on 3 mm standoffs, chip down."""
    d = D
    return cq.Workplane("XY").workplane(offset=d.z_core_plate - 4.6).rect(25.4, 17.8).extrude(1.6)


def sensors() -> cq.Workplane:
    d = D
    z = d.z_sensor - 3.5
    yc = d.leg_w / 2 + 12
    a = cq.Workplane("XY").workplane(offset=z).center(d.sensor_r - 8, yc).rect(13, 18).extrude(1.6)
    b = cq.Workplane("XY").workplane(offset=z).center(d.sensor_r + 8, yc).rect(14, 14).extrude(1.6)
    return rot(a.union(b), 45)


def tether_eye() -> cq.Workplane:
    """M5 long-shank eye bolt: through the dome into the avionics-box column."""
    d = D
    z0 = d.z_core_plate + d.core_plate_t + d.avionics_box[2] - 8
    top = d.z_pod_shell_top + d.pod_dome_h + 3
    rod = cq.Workplane("XY").workplane(offset=z0).circle(2.5).extrude(top - z0)
    collar = cq.Workplane("XY").workplane(offset=top).circle(5).extrude(2)
    eye = (cq.Workplane("XZ").center(0, top + 9).circle(7).circle(4).extrude(1.5, both=True))
    return rod.union(collar).union(eye)
