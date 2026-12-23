"""Mass, centre of mass and inertia of the whole vehicle from the CAD model."""

from __future__ import annotations

import numpy as np
from OCP.BRepGProp import BRepGProp
from OCP.GProp import GProp_GProps

from assembly import ALLOWANCES, PETG_G_CM3, Item


def _vol_props(shape):
    props = GProp_GProps()
    BRepGProp.VolumeProperties_s(shape.val().wrapped, props)
    v = props.Mass()  # mm^3 for unit density
    c = props.CentreOfMass()
    m = props.MatrixOfInertia()  # about own COM, unit density, mm^5
    I = np.array([[m.Value(i, j) for j in (1, 2, 3)] for i in (1, 2, 3)])
    return v, np.array([c.X(), c.Y(), c.Z()]), I


def compute(items: list[Item]):
    rows = []  # (name, kind, mass_g, com_mm, I_own_g_mm2)
    for it in items:
        v, c, I_unit = _vol_props(it.shape)
        if it.kind == "printed":
            m = v / 1000 * PETG_G_CM3 * it.fill
        else:
            m = it.mass_g
        rho = m / v  # g/mm^3, uniform over the modelled shape
        rows.append((it.name, it.kind, m, c, I_unit * rho))
    for name, m, pos in ALLOWANCES:
        rows.append((name, "allowance", m, np.array(pos), np.zeros((3, 3))))

    M = sum(r[2] for r in rows)
    com = sum(r[2] * r[3] for r in rows) / M
    I = np.zeros((3, 3))
    for _, _, m, c, Io in rows:
        d = c - com
        I += Io + m * (np.dot(d, d) * np.eye(3) - np.outer(d, d))
    return {"rows": rows, "mass_g": M, "com_mm": com, "inertia_g_mm2": I}
