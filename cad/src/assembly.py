"""The full vehicle: every part, its colour, and how its mass is modelled."""

from __future__ import annotations

from dataclasses import dataclass

import cadquery as cq

import parts as P
from dims import DIAG_ANGLES, VANE_ANGLES

PETG_G_CM3 = 1.27


@dataclass
class Item:
    name: str            # file / part name
    shape: cq.Workplane
    color: tuple         # RGB 0-1 for renders
    kind: str            # "printed" or "bought"
    mass_g: float | None = None   # bought: catalogue mass (CONFIRM); printed: computed
    fill: float = 1.0    # printed: fraction of solid volume actually printed
    group: str = ""      # exploded-view group
    qty_note: str = ""


GREY = (0.62, 0.66, 0.70)
DARK = (0.24, 0.25, 0.27)
ORANGE = (0.95, 0.45, 0.12)
BLACK = (0.08, 0.08, 0.09)
STEEL = (0.75, 0.75, 0.78)
PCB_GREEN = (0.10, 0.40, 0.22)
PCB_BLUE = (0.10, 0.25, 0.55)
BATT = (0.20, 0.35, 0.80)


def build(vane_deflect_deg=0.0) -> list[Item]:
    """vane_deflect_deg: one angle for all four vanes, or a list of four."""
    defl = (list(vane_deflect_deg) if isinstance(vane_deflect_deg, (list, tuple))
            else [vane_deflect_deg] * 4)
    items: list[Item] = [
        Item("duct", P.duct(), GREY, "printed", fill=1.0, group="duct"),
        Item("motor_hub", P.motor_hub(), DARK, "printed", fill=0.8, group="hub"),
        Item("motor_hub_top", P.motor_hub_top(), DARK, "printed", fill=0.8, group="hub"),
        Item("sensor_bracket", P.sensor_bracket(45.0), DARK, "printed", fill=0.8, group="legs"),
        Item("pod_dome", P.pod_dome(), GREY, "printed", fill=1.0, group="dome"),
        Item("pod_shell", P.pod_shell(), DARK, "printed", fill=1.0, group="shell"),
        Item("pod_bowl", P.pod_bowl(), GREY, "printed", fill=1.0, group="bowl"),
        Item("core_plate", P.core_plate(), (0.80, 0.82, 0.85), "printed", fill=0.8, group="core"),
        Item("avionics_box", P.avionics_box(), DARK, "printed", fill=1.0, group="core"),
    ]
    for i, ang in enumerate(VANE_ANGLES, start=1):
        items.append(Item(f"vane_{i}", P.vane(ang, defl[i - 1]), ORANGE, "printed",
                          fill=0.9, group="vanes"))
        items.append(Item(f"servo_{i}", P.servo(ang), BLACK, "bought", 13.0, group="duct"))
    for i, ang in enumerate(DIAG_ANGLES, start=1):
        items.append(Item(f"leg_{i}", P.leg(ang), DARK, "printed", fill=0.7, group="legs"))
        items.append(Item(f"pylon_{i}", P.pylon(ang), DARK, "printed", fill=0.8, group="pylons"))
    items += [
        Item("motor_upper", P.motor(True), STEEL, "bought", 33.0, group="hub"),
        Item("motor_lower", P.motor(False), STEEL, "bought", 33.0, group="hub"),
        Item("prop_upper", P.prop(True), BLACK, "bought", 4.5, group="hub"),
        Item("prop_lower", P.prop(False), BLACK, "bought", 4.5, group="hub"),
        Item("esc_4in1", P.esc(), PCB_BLUE, "bought", 7.2, group="hub"),
        Item("battery", P.battery(), BATT, "bought", 185.0, group="core"),
        Item("teensy41", P.teensy(), PCB_GREEN, "bought", 6.0, group="core"),
        Item("receiver_bec", P.receiver_bec(), BLACK, "bought", 12.0, group="core"),
        Item("imu_bno085", P.imu_board(), PCB_BLUE, "bought", 3.0, group="core"),
        Item("range_flow_sensors", P.sensors(), PCB_GREEN, "bought", 5.0, group="legs"),
        Item("tether_eye", P.tether_eye(), STEEL, "bought", 9.0, group="core"),
    ]
    return items


# Mass that has no single shape: wires, connectors, screws, inserts, strap.
# (name, mass_g, position_mm) - CONFIRM by weighing the build.
ALLOWANCES = [
    # Battery + and - leads run down opposite pylons (1 and 3), servo/sensor
    # harness down pylons 2 and 4, so the wiring mass stays symmetric.
    ("power lead, pylon 1 (+)", 15.0, (57.0, 57.0, 225.0)),
    ("power lead, pylon 3 (-)", 15.0, (-57.0, -57.0, 225.0)),
    ("signal harness, pylon 2", 8.0, (-57.0, 57.0, 225.0)),
    ("signal harness, pylon 4", 8.0, (57.0, -57.0, 225.0)),
    ("ESC leads + motor wires in the duct", 15.0, (0.0, 0.0, 137.0)),
    ("pod wiring, XT60, servo leads", 35.0, (0.0, 0.0, 300.0)),
    ("screws, inserts (duct)", 18.0, (0.0, 0.0, 115.0)),
    ("screws, inserts, strap (pod)", 14.0, (0.0, 0.0, 320.0)),
]
