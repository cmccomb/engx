# Changelog

## 0.1.2 — 2026-12-22

- Add the resistive flow heater, which combines circuitx heater power,
  fluidx branch flows, and a steady energy balance for heated and mixed
  outlet temperatures.
- Bundle worked ASCII walkthroughs alongside all three runnable examples.

## 0.1.1 — 2026-12-22

- Give each crate the same README layout with a runnable quick start,
  capabilities, examples, and API links.
- Ship two cross-crate examples with `engx`. The linkage-loaded deck passes
  loads from `linkagex` through `framex` to `trussx`. The motor-driven pump
  balances `circuitx` motor torque against the `fluidx` hydraulic load.
- Resolve dependencies between crates through crates.io.

## 0.1.0

- `framex` provides linear static analysis of two- and three-dimensional
  frames and trusses. Spatial bar-only models assemble only translational
  degrees of freedom.
- `circuitx` provides linear DC and AC analysis of grounded circuits, including
  reactive branches and voltage-controlled sources.
- `linkagex` provides planar four-bar sweeps and position analysis for planar
  and spatial rigid-link mechanisms.
- `fluidx` provides steady incompressible network analysis with elevation,
  imposed pressure rise, and linear or quadratic pipe losses.
- `engx` re-exports those libraries and `trussx`.
