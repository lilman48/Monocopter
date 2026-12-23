# CAD

The whole airframe is a **parametric model** written in Python with
[CadQuery](https://cadquery.readthedocs.io). The electronics pod follows the
design started in Onshape (capsule with domed cap, dark middle shell, tail
cone, core plate, battery cage and IMU underneath); the duct, rotor hub, vanes,
servo cradles, legs and pylons complete it. Every dimension is in one file,
so a change (a different servo, a bigger battery) is one edit and a rebuild.

![Exploded view](renders/exploded.png)

| Folder / file | What |
|---|---|
| [`src/dims.py`](src/dims.py) | every dimension, tagged HARD / TARGET / CONFIRM like [`DESIGN_CONSTRAINTS.md`](DESIGN_CONSTRAINTS.md) |
| [`src/parts.py`](src/parts.py) | one function per part |
| [`src/assembly.py`](src/assembly.py) | the vehicle: parts, colours, bought-part masses, wiring allowances |
| [`src/checks.py`](src/checks.py) | clearance numbers + interference check at 0°, ±25° and alternating ±25° vane deflection (runs in CI) |
| [`src/printcheck.py`](src/printcheck.py) | turns every part to its print orientation and measures the overhangs that would need support (runs in CI) |
| [`src/build.py`](src/build.py) | rebuilds everything; `PRINT_PLAN` holds each part's print orientation |
| [`src/massprops.py`](src/massprops.py) | mass, centre of mass and inertia tensor from the solids |
| `step/` | `monocopter_assembly.step` (coloured, import into Onshape) + each printed part |
| `stl/` | print-ready parts, placed on the bed |
| `renders/` | hero, section, exploded, bottom, duct and pod views, turntable GIF |
| [`mass_properties.md`](mass_properties.md) | generated mass table (feeds `params/vehicle.yaml`) |

## Rebuild

```
pip install -r cad/requirements.txt
cd cad
python src/build.py              # checks, STEP, STL, mass properties, renders (~1 min)
python src/build.py --no-render  # skip the images
python src/checks.py --strict    # just the fit checks
python src/printcheck.py --strict  # just the print check
```

## Getting mass properties into the simulation

`build.py` writes [`mass_properties.md`](mass_properties.md) and
`mass_properties.json`. Copy mass, inertia (xx, yy, zz) and the vane numbers
into [`../params/vehicle.yaml`](../params/vehicle.yaml), then from the repo root
run `python -m monocopter_sim design` to regenerate the gains. Once the real
vehicle exists, weigh it and use the real mass instead.

## Working in Onshape

Import `step/monocopter_assembly.step` into the Onshape document: each part
arrives as its own body with its colour. If you redesign a part in Onshape,
export it as STEP and keep `dims.py` in step with the dimensions the other
parts depend on (duct bore, vane hinge height, pod diameter).
