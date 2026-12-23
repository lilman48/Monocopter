# Parameters

The single source of truth for numbers shared by the simulation and the firmware.

| File | Holds | Filled from |
|---|---|---|
| `vehicle.yaml` | Mass, inertia, motor/thrust constants, duct and vane geometry | CAD (Onshape mass properties) and thrust-stand tests |
| `controller.yaml` | Controller tuning weights, limits, control rate | Simulation and gimbal-stand tuning |

Values marked `# CAD` come from the parametric CAD model
([`cad/mass_properties.md`](../cad/mass_properties.md)). Values marked
`# ESTIMATE` are placeholders taken from the reference project or rough
calculations. Replace them with measured values as the project progresses,
then regenerate the gains: `python -m monocopter_sim design`.

All values are SI units; each key name says its unit (`mass_kg`, `omega_max_rad_s`).
