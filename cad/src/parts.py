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
def duct() -> cq.Workplane:
    d = D
    ri, ro, lr = d.duct_r, d.duct_ro, d.lip_r
    # Wall + quarter-round inlet lip (2 mm shell around the lip radius).
    outer_arc = arc_pts(ri + lr, d.z_cyl_top, lr - d.duct_wall, 180, 90)
    inner_arc = arc_pts(ri + lr, d.z_cyl_top, lr, 90, 180)
    prof = [(ri, d.z_exit), (ro, d.z_exit)] + outer_arc + inner_arc
    body = revolve_profile(prof)

    # Stiffening rings.
    for z in d.rib_z:
        ring = (cq.Workplane("XY").workplane(offset=z)
                .circle(ro + d.rib_t).circle(ro - 0.5).extrude(d.rib_h))
        body = body.union(ring)
    # Exit ring (protects the vane trailing edges).
    body = body.union(cq.Workplane("XY").workplane(offset=d.z_exit)
                      .circle(ro + 1.5).circle(ri).extrude(4))
    # Lip skirt that the pylon feet bolt to.
    skirt = (cq.Workplane("XY").workplane(offset=d.z_cyl_top - 12)
             .circle(d.lip_ro).circle(ro - 0.5).extrude(2.0))
    body = body.union(skirt)

    # Servo cradles + vane ports.
    for ang in VANE_ANGLES:
        body = body.union(rot(servo_cradle(), ang))
        port = (cq.Workplane("YZ").workplane(offset=ri - 3)
                .center(0, d.z_vane_hinge).circle(d.vane_port_d / 2).extrude(10))
        body = body.cut(rot(port, ang))

    # Leg bosses, strut bosses and pylon bosses on the diagonals.
    for ang in DIAG_ANGLES:
        leg_pad = cq.Workplane("XY")
        for zb in (d.z_leg_bot_attach + 6, d.z_leg_top - 6):
            leg_pad = leg_pad.union(cq.Workplane("XY").box(4, 14, 12, centered=(False, True, True))
                                    .translate((ro - 1, 0, zb)))
        strut_pad = (cq.Workplane("XY").box(5, 14, 22, centered=(False, True, False))
                     .translate((ro - 1, 0, d.z_hub_low - 2)))
        boss = rot(leg_pad.union(strut_pad), ang)
        body = body.union(boss)
        # M3 holes through the wall for strut and leg screws.
        for z in (d.z_hub_low + 9, d.z_leg_bot_attach + 6, d.z_leg_top - 6):
            h = (cq.Workplane("YZ").workplane(offset=ri - 2).center(0, z)
                 .circle(1.6).extrude(12))
            body = body.cut(rot(h, ang))
    # Wire pass-through (leg 1 diagonal) for the ESC harness.
    wp = (cq.Workplane("YZ").workplane(offset=ri - 2).center(9, d.z_hub_low + 20)
          .rect(6, 4).extrude(12))
    body = body.cut(rot(wp, 45))
    # Keep the flow path clear: re-cut the bore.
    bore = cq.Workplane("XY").workplane(offset=d.z_exit - 1).circle(ri).extrude(
        d.z_cyl_top - d.z_exit + 1)
    return body.cut(bore)


def servo_cradle() -> cq.Workplane:
    """Open frame on the duct's outside that holds one servo on vane 1's axis
    (+x). The servo shaft points radially inward."""
    d = D
    zc = d.z_vane_hinge + (d.servo_l / 2 - d.servo_shaft_from_end)
    r0 = d.servo_r0
    tab_r = r0 + 6.0  # tabs sit ~6 mm below the servo's top face (CONFIRM)
    w = d.servo_w + 4
    # Two arms from the wall out to the tab plane, above and below the body.
    arms = cq.Workplane("XY")
    for s in (+1, -1):
        zt = zc + s * (d.servo_tab_span / 2 - 1.5)
        arm = (cq.Workplane("XY").box(tab_r + 2.5 - d.duct_ro + 1, w, 4,
                                      centered=(False, True, True))
               .translate((d.duct_ro - 1, 0, zt)))
        hole = (cq.Workplane("XY").workplane(offset=zt - 5).center(tab_r, 0)
                .circle(1.0).extrude(10))
        arms = arms.union(arm.cut(hole))
    # Side web joining the arms (stiffness).
    web = (cq.Workplane("XY").box(tab_r - d.duct_ro, 2.0, d.servo_tab_span + 1,
                                  centered=(False, True, True))
           .translate((d.duct_ro - 0.5, w / 2 - 1, zc)))
    return arms.union(web)


# --------------------------------------------------------------------------- motor hub
def motor_hub() -> cq.Workplane:
    d = D
    t = d.hub_plate_t
    hub = cq.Workplane("XY")
    for z0 in (d.z_hub_low, d.z_hub_high - t):
        plate = cq.Workplane("XY").workplane(offset=z0).circle(d.hub_d / 2).extrude(t)
        plate = plate.cut(cq.Workplane("XY").workplane(offset=z0 - 1).circle(4.5).extrude(t + 2))
        for sx in (-1, 1):
            for sy in (-1, 1):
                plate = plate.cut(cq.Workplane("XY").workplane(offset=z0 - 1)
                                  .center(sx * d.motor_holes / 2, sy * d.motor_holes / 2)
                                  .circle(1.6).extrude(t + 2))
        hub = hub.union(plate)
    # ESC standoff holes on the lower plate (20x20 pattern turned 45 deg).
    for ang in VANE_ANGLES:
        x, y = polar(d.esc_holes / math.sqrt(2), ang)
        hub = hub.cut(cq.Workplane("XY").workplane(offset=d.z_hub_low - 1)
                      .center(x, y).circle(1.1).extrude(t + 2))
    # Four airfoil-ish struts on the diagonals, full bay height, to the wall.
    h = d.z_hub_high - d.z_hub_low
    for ang in DIAG_ANGLES:
        L = d.duct_r - d.hub_d / 2 + 4
        strut = (cq.Workplane("XZ").workplane(offset=0)
                 .center(d.hub_d / 2 - 4 + L / 2, d.z_hub_low + h / 2)
                 .rect(L, h).extrude(d.strut_t / 2, both=True))
        strut = strut.edges("|X").fillet(1.8)
        pad = (cq.Workplane("XY").box(4, 12, h, centered=(False, True, False))
               .translate((d.duct_r - 4, 0, d.z_hub_low)))
        hole = (cq.Workplane("YZ").workplane(offset=d.duct_r - 12).center(0, d.z_hub_low + 9)
                .circle(2.0).extrude(12))  # heat-set insert M3
        s = strut.union(pad).cut(hole)
        # Wire groove on top of the leg-1 strut.
        if ang == 45:
            s = s.cut(cq.Workplane("XY").box(L, 2.5, 3, centered=(False, True, False))
                      .translate((d.hub_d / 2 - 2, 0, d.z_hub_high - 3)))
        hub = hub.union(rot(s, ang))
    # Open ESC bay windows between struts (air cools the ESC).
    return hub


# --------------------------------------------------------------------------- vanes
def naca0012(chord, n=40):
    up, lo = [], []
    for k in range(n + 1):
        b = math.pi * k / n
        x = (1 - math.cos(b)) / 2
        yt = 5 * 0.12 * (0.2969 * math.sqrt(x) - 0.1260 * x - 0.3516 * x**2
                         + 0.2843 * x**3 - 0.1036 * x**4)
        up.append((x * chord, yt * chord))
        lo.append((x * chord, -yt * chord))
    return up + lo[::-1][1:-1]


def vane(angle_deg: float = 0.0, deflect_deg: float = 0.0) -> cq.Workplane:
    """One thrust vane on +x, then turned to its station. Chord vertical,
    leading edge up, hinge axis radial at quarter chord."""
    d = D
    zh = d.z_vane_hinge
    pts = [(yt, zh + d.vane_hinge_frac * d.vane_chord - x) for x, yt in naca0012(d.vane_chord)]
    # Workplane YZ: local x -> global Y, local y -> global Z, extrude along +X.
    blade = (cq.Workplane("YZ").workplane(offset=d.vane_r_in)
             .polyline(pts).close().extrude(d.vane_span))
    stub = (cq.Workplane("YZ").workplane(offset=d.vane_r_out - 1)
            .center(0, zh).circle(d.vane_stub_d / 2)
            .extrude(d.duct_ro + d.vane_stub_out - d.vane_r_out + 1))
    v = blade.union(stub)
    # Horn screw holes (2x M2 on 10 mm) and spline-nub recess in the stub face.
    face_x = d.duct_ro + d.vane_stub_out
    for dz in (-5, 5):
        v = v.cut(cq.Workplane("YZ").workplane(offset=face_x - 6).center(0, zh + dz)
                  .circle(0.8).extrude(7))
    v = v.cut(cq.Workplane("YZ").workplane(offset=face_x - 2).center(0, zh)
              .circle(3.0).extrude(3))
    if deflect_deg:
        v = v.rotate((0, 0, zh), (1, 0, zh), deflect_deg)
    return rot(v, angle_deg)


# --------------------------------------------------------------------------- legs
def leg(angle_deg: float) -> cq.Workplane:
    """Swept landing leg: bolts to the duct boss, ends in a ball foot."""
    d = D
    r0 = d.duct_ro + 5
    pts = [(r0, d.z_leg_top), (r0 + 22, d.z_leg_top - 18),
           (d.foot_r - 10, 18), (d.foot_r, 6)]
    path = cq.Workplane("XZ").spline(pts, includeCurrent=False)
    sec = cq.Workplane(cq.Plane(origin=(pts[0][0], 0, pts[0][1]),
                                xDir=(0, 1, 0), normal=(1, -0.82, 0)))
    # Sweep a rounded rectangle along the leg's centre line.
    body = (cq.Workplane("YZ").workplane(offset=0)
            .center(0, 0).rect(d.leg_w, d.leg_t))
    leg_solid = (cq.Workplane(cq.Plane(origin=(pts[0][0], 0, pts[0][1]),
                                       xDir=(0, 1, 0),
                                       normal=_tangent(pts[0], pts[1])))
                 .rect(d.leg_w, d.leg_t).sweep(path, transition="round"))
    # Attachment plate against the duct boss + lower brace to the boss bottom.
    plate = (cq.Workplane("XY").box(4, 14, d.z_leg_top - d.z_leg_bot_attach + 6,
                                    centered=(False, True, False))
             .translate((d.duct_ro + 3, 0, d.z_leg_bot_attach - 3)))
    brace_path = cq.Workplane("XZ").spline(
        [(r0, d.z_leg_bot_attach), (r0 + 30, d.z_leg_bot_attach - 15), (d.foot_r - 38, 30)],
        includeCurrent=False)
    brace = (cq.Workplane(cq.Plane(origin=(r0, 0, d.z_leg_bot_attach), xDir=(0, 1, 0),
                                   normal=_tangent((r0, d.z_leg_bot_attach),
                                                   (r0 + 30, d.z_leg_bot_attach - 15))))
             .rect(7, 5).sweep(brace_path, transition="round"))
    foot = cq.Workplane("XY").sphere(7).translate((d.foot_r, 0, 7))
    out = leg_solid.union(plate).union(brace).union(foot)
    for z in (d.z_leg_bot_attach + 6, d.z_leg_top - 6):
        out = out.cut(cq.Workplane("YZ").workplane(offset=d.duct_ro).center(0, z)
                      .circle(1.6).extrude(12))
    if angle_deg == 45.0:
        out = out.union(sensor_bracket())
    return rot(out, angle_deg)


def _tangent(a, b):
    tx, tz = b[0] - a[0], b[1] - a[1]
    L = math.hypot(tx, tz)
    return (tx / L, 0, tz / L)


def sensor_bracket() -> cq.Workplane:
    """Platform on leg 1 for the VL53L1X and PMW3901, looking straight down."""
    d = D
    pad = (cq.Workplane("XY").box(34, 24, 3).translate((d.sensor_r, 0, d.z_sensor + 1.5)))
    win = cq.Workplane("XY").box(10, 8, 5).translate((d.sensor_r - 8, 0, d.z_sensor + 1.5))
    win2 = cq.Workplane("XY").box(8, 8, 5).translate((d.sensor_r + 8, 0, d.z_sensor + 1.5))
    neck = (cq.Workplane("XY").box(10, 8, 26).translate((d.sensor_r - 12, 0, d.z_sensor + 13)))
    return pad.cut(win).cut(win2).union(neck)


# --------------------------------------------------------------------------- pod
def _dome_pts(a, b, n=30, flat_r=0.0):
    pts = []
    for k in range(n + 1):
        t = math.pi / 2 * k / n
        r, z = a * math.cos(t), b * math.sin(t)
        if r < flat_r:
            break
        pts.append((r, z))
    return pts


def pod_dome() -> cq.Workplane:
    d = D
    z0 = d.z_pod_shell_top
    a, b, w = d.pod_r, d.pod_dome_h, d.pod_wall
    boss_r = d.tether_boss_d / 2
    outer = _dome_pts(a, b, flat_r=boss_r)
    z_flat = outer[-1][1]
    inner = _dome_pts(a - w, b - w, flat_r=boss_r - 3)
    prof = [(p[0], z0 + p[1]) for p in outer] + [(0, z0 + z_flat), (0, z0 + z_flat - 3),
                                                 (inner[-1][0], z0 + z_flat - 3)]
    prof += [(p[0], z0 + p[1]) for p in reversed(inner)]
    dome = revolve_profile(prof)
    # Raised tether boss ring (Adam's apex cap).
    dome = dome.union(cq.Workplane("XY").workplane(offset=z0 + z_flat)
                      .circle(boss_r).circle(boss_r - 2).extrude(3))
    dome = dome.union(cq.Workplane("XY").workplane(offset=z0 + z_flat - 3)
                      .circle(boss_r).extrude(3))
    dome = dome.cut(cq.Workplane("XY").workplane(offset=z0 + z_flat - 5)
                    .circle(d.tether_hole_d / 2).extrude(12))
    # Spigot that drops into the shell (locates the dome).
    spig = (cq.Workplane("XY").workplane(offset=z0 - 5)
            .circle(a - 1.2 - 0.25).circle(a - 1.2 - 1.45).extrude(5.5))  # shell wall 1.2
    return dome.union(spig)


def pod_shell() -> cq.Workplane:
    """Adam's dark middle shell: structural ring between the pylons and the
    core plate."""
    d = D
    r, w = d.pod_r, 1.2
    z0, z1 = d.z_pod_shell_bot, d.z_pod_shell_top
    shell = cq.Workplane("XY").workplane(offset=z0).circle(r).circle(r - w).extrude(z1 - z0)
    # Ledge that carries the core plate.
    ledge = (cq.Workplane("XY").workplane(offset=d.z_core_plate - 3)
             .circle(r - w + 0.1).circle(r - 5).extrude(3))
    shell = shell.union(ledge)
    for ang in DIAG_ANGLES:
        # Core-plate screw bosses.
        bx, by = polar(r - 6, ang)
        boss = (cq.Workplane("XY").workplane(offset=d.z_core_plate - 10)
                .center(bx, by).circle(3.5).extrude(10))
        boss = boss.cut(cq.Workplane("XY").workplane(offset=d.z_core_plate - 9)
                        .center(bx, by).circle(2.0).extrude(10))
        shell = shell.union(boss)
        # External pylon pads at the bottom of the shell.
        pad = (cq.Workplane("XY").box(4, 16, 16, centered=(False, True, False))
               .translate((r - 1, 0, z0)))
        hole = (cq.Workplane("YZ").workplane(offset=r - 4).center(0, z0 + 8)
                .circle(2.0).extrude(10))
        shell = shell.union(rot(pad, ang)).cut(rot(hole, ang))
    # Bowl attachment: 3 thumb-screw bosses at the bottom edge.
    for ang in (0, 120, 240):
        bx, by = polar(r - 4.5, ang + 15)
        boss = (cq.Workplane("XY").workplane(offset=z0).center(bx, by).circle(3.0).extrude(8))
        boss = boss.cut(cq.Workplane("XY").workplane(offset=z0 - 1).center(bx, by)
                        .circle(2.0).extrude(8))
        shell = shell.union(boss)
    return shell.cut(cq.Workplane("XY").workplane(offset=z0 - 1)
                     .circle(r - 5 - 0.01).extrude(0.5))


def _tail_outer():
    d = D
    r = d.pod_r
    zb, zt = d.z_pod_band_bot, d.z_pod_tip
    L = zb - zt
    # Ogee tail: convex shoulder, concave point (as in Adam's model).
    pts = []
    n = 30
    for k in range(n + 1):
        s = k / n
        z = zb - L * s
        rr = r * (1 - s ** 1.6) ** 0.85
        pts.append((rr, z))
    pts[-1] = (0.0, zt)
    return pts


def pod_bowl() -> cq.Workplane:
    d = D
    r, w = d.pod_r, d.pod_wall
    zb = d.z_pod_band_bot
    zt = d.z_pod_shell_bot
    outer = [(r, zt)] + _tail_outer()
    tail = _tail_outer()
    inner = offset_polyline(tail, -w)  # listed rim -> tip; negative = inward
    inner = [p for p in inner if p[0] > 1.0]
    inner[-1] = (0.0, inner[-1][1] + 0.5)
    prof = outer + list(reversed(inner)) + [(r - w, zb), (r - w, zt)]
    bowl = revolve_profile(prof)
    # Three tabs inside the rim: knurled M3 thumb screws go up into the shell bosses.
    for ang in (0, 120, 240):
        bx, by = polar(r - 4.5, ang + 15)
        tab = (cq.Workplane("XY").workplane(offset=zt - 3).center(bx, by)
               .rect(9, 9).extrude(3))
        tab = tab.cut(cq.Workplane("XY").workplane(offset=zt - 4).center(bx, by)
                      .circle(1.7).extrude(5))
        bowl = bowl.union(tab)
    # Cooling vents near the tip: inlet suction pulls air down through the pod.
    for k in range(6):
        ang = 60 * k
        x, y = polar(22, ang)
        v = cq.Workplane("XY").workplane(offset=zb - 30).center(x, y).circle(2.5).extrude(14)
        bowl = bowl.cut(v)
    return bowl


def core_plate() -> cq.Workplane:
    d = D
    z0, t = d.z_core_plate, d.core_plate_t
    p = cq.Workplane("XY").workplane(offset=z0).circle(d.core_plate_d / 2).extrude(t)
    for ang in DIAG_ANGLES:
        x, y = polar(d.pod_r - 6, ang)
        p = p.cut(cq.Workplane("XY").workplane(offset=z0 - 1).center(x, y).circle(1.7).extrude(t + 2))
    # Wire pass-throughs and lightening holes.
    for ang in VANE_ANGLES:
        x, y = polar(43, ang)
        p = p.cut(cq.Workplane("XY").workplane(offset=z0 - 1).center(x, y).slot2D(26, 12, ang + 90)
                  .extrude(t + 2))
    for ang in DIAG_ANGLES:
        x, y = polar(36, ang)
        p = p.cut(cq.Workplane("XY").workplane(offset=z0 - 1).center(x, y).circle(6)
                  .extrude(t + 2))
    p = p.cut(cq.Workplane("XY").workplane(offset=z0 - 1).rect(44, 30).extrude(t + 2)
              .edges("|Z").fillet(4))
    # Battery cage: four L rails hanging below, plus a bottom frame.
    bw = d.battery[0] / 2 + 1.5
    cage_bot = z0 - d.battery[2] - 8
    for sx in (-1, 1):
        for sy in (-1, 1):
            rail = (cq.Workplane("XY").workplane(offset=cage_bot)
                    .center(sx * (bw + d.cage_rail / 2 - 1.5), sy * (bw + d.cage_rail / 2 - 1.5))
                    .rect(d.cage_rail, d.cage_rail).extrude(z0 - cage_bot))
            notch = (cq.Workplane("XY").workplane(offset=cage_bot - 1)
                     .center(sx * (bw + d.cage_rail / 2), sy * (bw + d.cage_rail / 2))
                     .rect(d.cage_rail - 1.6, d.cage_rail - 1.6).extrude(z0 - cage_bot + 2))
            p = p.union(rail.cut(notch))
    frame = (cq.Workplane("XY").workplane(offset=cage_bot)
             .rect(2 * bw + 2 * d.cage_rail - 3, 2 * bw + 2 * d.cage_rail - 3)
             .rect(2 * bw - 6, 2 * bw - 6).extrude(3))
    bar = cq.Workplane("XY").workplane(offset=cage_bot).rect(2 * bw, 6).extrude(3)
    p = p.union(frame).union(bar)
    # IMU pad under the cage, on the axis (Adam's PCB location).
    imu = (cq.Workplane("XY").workplane(offset=cage_bot - 7).rect(28, 22).extrude(2)
           .union(cq.Workplane("XY").workplane(offset=cage_bot - 5)
                  .rect(22, 16, forConstruction=True).vertices().circle(2.0).extrude(5)))
    p = p.union(imu)
    # Tether boss (M8 heat-set insert) on the axis.
    p = p.union(cq.Workplane("XY").workplane(offset=z0 + t).circle(7).extrude(6))
    p = p.cut(cq.Workplane("XY").workplane(offset=z0 + 1).circle(5.0).extrude(12))
    return p


def avionics_box() -> cq.Workplane:
    """Open-top box on the core plate: Teensy 4.1 on one side, receiver and
    BEC on the other, tether boss through the middle."""
    d = D
    L, W, H = d.avionics_box
    z0 = d.z_core_plate + d.core_plate_t
    box = (cq.Workplane("XY").workplane(offset=z0).rect(L, W).extrude(H)
           .faces(">Z").shell(-1.2))
    box = box.edges("|Z").fillet(3)
    box = box.cut(cq.Workplane("XY").workplane(offset=z0 - 1).circle(7.4).extrude(H + 2))
    box = box.union(cq.Workplane("XY").workplane(offset=z0).circle(9).circle(7.4).extrude(H))
    # Port windows: USB (one end) and microSD (other end) of the Teensy.
    for sx in (-1, 1):
        box = box.cut(cq.Workplane("YZ").workplane(offset=sx * L / 2 - 3)
                      .center(-W / 4, z0 + 9).rect(14, 9).extrude(6))
    return box


def pylon(angle_deg: float) -> cq.Workplane:
    d = D
    a = (d.lip_ro + 2.0, d.z_cyl_top - 10)            # foot on the lip skirt
    b = (d.pod_r + 3.0 + d.pylon_t / 2, d.z_pod_shell_bot + 8)
    L = math.hypot(b[0] - a[0], b[1] - a[1])
    n = _tangent(a, b)
    body = (cq.Workplane(cq.Plane(origin=(a[0], 0, a[1]), xDir=(0, 1, 0), normal=n))
            .ellipse(d.pylon_t / 2, d.pylon_chord / 2).extrude(L))
    foot = cq.Workplane("XY").box(16, 16, 4).translate((a[0], 0, a[1] - 2 + 0.01))
    head = cq.Workplane("XY").box(4, 16, 16).translate((d.pod_r + 3 + 2, 0, d.z_pod_shell_bot + 8))
    p = body.union(foot).union(head)
    p = p.cut(cq.Workplane("XY").workplane(offset=a[1] - 8).center(a[0], 0).circle(1.6).extrude(12))
    p = p.cut(cq.Workplane("YZ").workplane(offset=d.pod_r - 2).center(0, d.z_pod_shell_bot + 8)
              .circle(1.6).extrude(12))
    return rot(p, angle_deg)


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
    z1 = d.z_core_plate - 2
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
    d = D
    cage_bot = d.z_core_plate - d.battery[2] - 8
    return cq.Workplane("XY").workplane(offset=cage_bot - 9).rect(25.4, 17.8).extrude(1.6)


def sensors() -> cq.Workplane:
    d = D
    z = d.z_sensor - 2
    a = cq.Workplane("XY").workplane(offset=z).center(d.sensor_r - 8, 0).rect(13, 18).extrude(2)
    b = cq.Workplane("XY").workplane(offset=z).center(d.sensor_r + 8, 0).rect(14, 14).extrude(2)
    return rot(a.union(b), 45)


def tether_eye() -> cq.Workplane:
    d = D
    z0 = d.z_core_plate + 2
    top = d.z_pod_shell_top + d.pod_dome_h + 4
    rod = cq.Workplane("XY").workplane(offset=z0).circle(4).extrude(top - z0)
    eye = (cq.Workplane("XZ").center(0, top + 9).circle(9).circle(5).extrude(2.5, both=True))
    return rod.union(eye)
