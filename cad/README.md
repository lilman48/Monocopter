# CAD

The airframe is designed in **Onshape**. *(Public document link coming soon.)*

- **Design rules and dimensions:** [`DESIGN_CONSTRAINTS.md`](DESIGN_CONSTRAINTS.md)
- **Exports:** put STEP files in `cad/step/`, printable STL files in `cad/stl/`,
  and renders in `cad/renders/`. Re-export whenever a released part changes.

## Getting mass properties into the simulation

1. In Onshape, open the full assembly with every part (battery, electronics,
   wiring allowance) included and real materials/masses assigned.
2. Open **Mass properties** (the scale icon, bottom right) with all parts selected.
3. Copy into [`../params/vehicle.yaml`](../params/vehicle.yaml):
   - `mass_kg` (kilograms)
   - `inertia_kg_m2` `xx`, `yy`, `zz` — the moments of inertia **about the center
     of mass**, converted to kg·m² (Onshape may show g·mm²: divide by 1 000 000 000).
4. Measure from the model and update the `vanes` and `duct` values.
5. Remove the `# ESTIMATE` comment from each value you replace.
6. Run `python -m monocopter_sim design` to regenerate the controller gains.
