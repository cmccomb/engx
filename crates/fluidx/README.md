# fluidx

Steady, incompressible flow in arbitrary pipe networks with imposed junction
pressures and volumetric injections or withdrawals. Each link accepts linear
and quadratic pressure losses, with flow reversal and an optional constant
pressure rise. Elevation is included through the piezometric pressure
`p + density * gravity * elevation`.

## Linear pipe losses

Use `laminar_pipe_resistance` for Hagen–Poiseuille resistance of a circular pipe.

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

## Nonlinear pipe networks

The pressure driving flow in the oriented pipe is the piezometric pressure
difference plus the link's pressure rise. The loss law is
`linear * Q + quadratic * Q * abs(Q)`. Use `darcy_pipe_loss` for a Darcy–Weisbach
coefficient with a supplied Darcy friction factor and minor-loss coefficient.
Use `set_pressure_rise` for a constant-pressure pump model. Pressure boundaries
and pressure outputs use static pressure, in Pa. The returned pipe pressure
drop is static pressure at the start minus static pressure at the end.

Use metre elevations and m³/s volumetric flow. One pressure boundary is
needed per connected component. Density and gravity are uniform and default
to 1000 kg/m³ and 9.80665 m/s². The Darcy friction factor is fixed per link
and can be chosen for the intended operating regime.
[Darcy–Weisbach and pipe-network modeling](https://github.com/USEPA/EPANET2.2/blob/master/User_Manual/docs/3_network_model.rst)
