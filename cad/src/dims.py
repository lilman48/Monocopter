"""Every dimension of the airframe, in one place (millimetres).

Frame (shared with the sim and firmware): z up along the motor axis, origin on
the axis at floor level when the vehicle sits on its legs. Vane 1 is on +x;
vanes 2-4 follow counter-clockwise seen from above. Legs, motor-mount struts
and pod pylons sit on the 45 degree diagonals, between the vanes.

Tags, as in DESIGN_CONSTRAINTS.md:
  HARD    set by physics or a part
  TARGET  a design choice; change it here and rebuild
  CONFIRM depends on the exact part bought; measure it and update
"""

from dataclasses import dataclass, field
import math


@dataclass(frozen=True)
class Dims:
    # --- Duct ---------------------------------------------------------------
    prop_d: float = 127.0          # CONFIRM true 5.0" prop (not 5.1")
    duct_id: float = 131.0         # TARGET 2 mm tip gap per side
    duct_wall: float = 1.6         # TARGET 4 perimeters + 3 hoop rings (was 2.0; saves ~28 g)
    z_exit: float = 55.0           # TARGET duct exit plane (vanes shrouded above it)
    z_cyl_top: float = 187.0       # TARGET where the cylinder turns into the inlet lip
    lip_r: float = 12.0            # TARGET inlet lip radius (8-12 mm)
    rib_z: tuple = (63.0, 118.0, 165.0)  # TARGET outer hoop rings (keep the bore round)
    rib_h: float = 3.0
    rib_t: float = 2.0

    # --- Propellers and motors (coaxial, back to back) -----------------------
    z_prop_low: float = 99.0       # lower prop plane
    z_prop_high: float = 175.0     # upper prop plane
    motor_d: float = 28.0          # CONFIRM 2207-class motor
    motor_h: float = 26.0          # CONFIRM mount face to prop seat
    prop_hub_h: float = 6.0
    motor_holes: float = 16.0      # CONFIRM 16x16 mm M3 pattern

    # --- Motor hub (two plates, ESC bay between, 4 struts to the wall) ------
    hub_d: float = 50.0            # plates must cover the four pillars around a 35 mm ESC
    hub_pillar_r: float = 21.5     # pillar centres (pillars join the plates; ESC fits inside)
    hub_pillar_d: float = 6.5
    hub_plate_t: float = 3.0
    z_hub_low: float = 128.0       # lower plate bottom = lower motor mount face
    z_hub_high: float = 146.0      # upper plate top = upper motor mount face
    strut_t: float = 4.5           # strut thickness (tangential)
    esc_holes: float = 20.0        # CONFIRM 20x20 4-in-1 ESC (35x35 board, M2), rotated 45 deg

    # --- Thrust vanes --------------------------------------------------------
    vane_chord: float = 30.0       # TARGET
    vane_r_in: float = 10.0        # TARGET inner tip radius (neighbours clear at opposite +/-25 deg)
    vane_r_out: float = 64.0       # TARGET outer tip radius (1.5 mm to the wall)
    vane_hinge_frac: float = 0.25  # HARD hinge at quarter chord
    z_vane_le: float = 87.0        # TARGET leading edge, 12 mm below the lower prop
    vane_stub_d: float = 16.0      # root stub that turns in the wall port
    vane_port_d: float = 17.0      # clearance port in the duct wall
    horn_hole_y: float = 5.5       # CONFIRM: double-arm horn holes at +/-5.5 mm (drill the horn to match)
    vane_stub_out: float = 4.0     # stub protrudes past the outer wall

    # --- Servos (EMAX ES08MD II class) --------------------------------------
    servo_l: float = 23.0          # CONFIRM body length (vertical here)
    servo_w: float = 12.0          # CONFIRM body width (tangential)
    servo_h: float = 24.5          # CONFIRM body height (radial, along the shaft)
    servo_tab_span: float = 32.5   # CONFIRM mounting-tab span
    servo_shaft_from_end: float = 6.0  # CONFIRM shaft centre from body end
    horn_stack: float = 8.0        # horn thickness + spline height

    # --- Landing legs --------------------------------------------------------
    foot_r: float = 145.0          # TARGET footprint radius (>= 1.5 x COM height dia)
    leg_w: float = 9.0             # every leg feature is this wide, so the leg prints flat
    leg_t: float = 7.0
    z_leg_top: float = 127.0       # upper leg bolt at 121 mm, clear of the strut screw at 135.5
    z_leg_bot_attach: float = 62.0

    # --- Down-facing sensors (on leg 1) --------------------------------------
    sensor_r: float = 100.0
    z_sensor: float = 90.0         # HARD flow sensor >= 80 mm above floor

    # --- Electronics pod (Adam's capsule) -----------------------------------
    pod_od: float = 120.0          # TARGET
    pod_wall: float = 0.9          # TARGET dome and tail are fairings (2 perimeters at 0.45)
    z_pod_band_bot: float = 267.0  # 70 mm above the lip: inlet curtain area ~2x duct area
    pod_band_h: float = 20.0
    pod_tail_len: float = 53.0     # long enough that the tail prints rim-down within 55 deg
    pod_shell_h: float = 60.0
    pod_dome_h: float = 44.0       # elliptical shoulder height (the cone above adds a little)
    tether_boss_d: float = 30.0
    tether_hole_d: float = 5.6     # M5 eye bolt passes through, threads into the avionics box

    core_plate_d: float = 113.4
    core_plate_t: float = 3.0
    battery: tuple = (36.0, 36.0, 76.0)  # CONFIRM 4S 1500 mAh (w, d, length)
    cage_rail: float = 5.0
    avionics_box: tuple = (72.0, 60.0, 26.0)

    # --- Pylons (duct lip to pod) -------------------------------------------
    pylon_w: float = 12.0          # flat bar, prints on its side
    pylon_t: float = 6.0
    ear_t: float = 5.0             # fins on the duct and pod the pylons bolt to

    # --- Derived -------------------------------------------------------------
    @property
    def duct_r(self) -> float:
        return self.duct_id / 2

    @property
    def duct_ro(self) -> float:
        return self.duct_r + self.duct_wall

    @property
    def z_lip_top(self) -> float:
        return self.z_cyl_top + self.lip_r

    @property
    def lip_ro(self) -> float:
        return self.duct_r + self.lip_r

    @property
    def z_vane_hinge(self) -> float:
        return self.z_vane_le - self.vane_hinge_frac * self.vane_chord

    @property
    def z_vane_te(self) -> float:
        return self.z_vane_le - self.vane_chord

    @property
    def vane_span(self) -> float:
        return self.vane_r_out - self.vane_r_in

    @property
    def vane_r_center(self) -> float:
        return (self.vane_r_in + self.vane_r_out) / 2

    @property
    def vane_area_mm2(self) -> float:
        return self.vane_span * self.vane_chord

    @property
    def servo_r0(self) -> float:
        """Radius of the servo's top (spline) face."""
        return self.duct_ro + self.vane_stub_out + self.horn_stack

    @property
    def pod_r(self) -> float:
        return self.pod_od / 2

    @property
    def z_pod_shell_bot(self) -> float:
        return self.z_pod_band_bot + self.pod_band_h

    @property
    def z_pod_shell_top(self) -> float:
        return self.z_pod_shell_bot + self.pod_shell_h

    @property
    def z_pod_tip(self) -> float:
        return self.z_pod_band_bot - self.pod_tail_len

    @property
    def z_core_plate(self) -> float:
        """Bottom face of the core plate (it sits on a ledge near the shell top)."""
        return self.z_pod_shell_top - 9.0

    @property
    def z_battery_top(self) -> float:
        """9 mm gap under the core plate for the IMU on its standoffs."""
        return self.z_core_plate - 9.0

    @property
    def z_cage_bot(self) -> float:
        return self.z_battery_top - self.battery[2] - 3.0

    @property
    def tip_gap(self) -> float:
        return (self.duct_id - self.prop_d) / 2


D = Dims()

VANE_ANGLES = [0.0, 90.0, 180.0, 270.0]   # vane i at (i-1)*90 deg
DIAG_ANGLES = [45.0, 135.0, 225.0, 315.0]  # legs, struts, pylons
