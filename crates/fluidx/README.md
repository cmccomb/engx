# fluidx

Steady, incompressible flow in linear pipe networks with imposed junction
pressures and volumetric injections or withdrawals. Each pipe uses
`pressure_drop = resistance * flow`. Use `laminar_pipe_resistance` for
Hagen–Poiseuille resistance of a circular pipe.

```rust
use fluidx::{laminar_pipe_resistance, PipeNetwork};

let mut network = PipeNetwork::new();
let inlet = network.add_junction();
let outlet = network.add_junction();
let resistance = laminar_pipe_resistance(0.001, 2.0, 0.01)?;
let pipe = network.add_pipe(inlet, outlet, resistance)?;
network.set_pressure(inlet, Some(100.0))?;
network.set_pressure(outlet, Some(0.0))?;
network.evaluate()?;

let result = network.pipe_result(pipe).unwrap();
assert!((result.flow - 100.0 / resistance).abs() < 1e-12);
# Ok::<(), fluidx::FluidError>(())
```

Use Pa, m³/s, and Pa·s/m³. Pressures share one reference and are interpreted
at a common elevation. At least one pressure boundary is needed per
connected component. This solver assumes linear hydraulic resistance.
