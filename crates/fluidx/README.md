[![crates.io](https://img.shields.io/crates/v/fluidx.svg)](https://crates.io/crates/fluidx)
[![docs.rs](https://docs.rs/fluidx/badge.svg)](https://docs.rs/fluidx)

# fluidx

Steady incompressible flow analysis for pipe networks.

Rust **1.87+**.

## Quick start

```toml
[dependencies]
fluidx = "0.1"
```

```rust
use fluidx::{laminar_pipe_resistance, PipeNetwork};

fn main() -> Result<(), fluidx::FluidError> {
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
    Ok(())
}
```

## Capabilities

- Set junction pressures, injection or withdrawal rates, and elevations.
  Each connected component needs a pressure boundary.
- Model linear and quadratic losses, flow reversal, and constant pressure
  rise. The pressure driving a pipe is the difference in
  `p + density * gravity * elevation` plus the pressure rise.
- Use `laminar_pipe_resistance` for Hagen–Poiseuille resistance or
  `darcy_pipe_loss` with a supplied Darcy friction factor and minor-loss
  coefficient. A link's loss is `linear * Q + quadratic * Q * abs(Q)`.
- Read static junction pressures, oriented flow rates, and reservoir
  exchanges. Each pipe's reported pressure drop is the start static
  pressure minus the end static pressure.

Use Pa, m³/s, and metres. Density and gravity are uniform and default to
1,000 kg/m³ and 9.80665 m/s². The Darcy friction factor is fixed for each link.

## Examples

The engx motor-driven pump example sends the solved discharge pressure back to the shaft torque balance. [Example source](https://github.com/cmccomb/engx/blob/main/examples/motor_driven_pump.rs)

## Reference

- [API documentation](https://docs.rs/fluidx)
- [Source](https://github.com/cmccomb/engx/tree/main/crates/fluidx)
- [engx workspace](https://github.com/cmccomb/engx)
- [Darcy–Weisbach and pipe-network modeling](https://github.com/USEPA/EPANET2.2/blob/master/User_Manual/docs/3_network_model.rst)

## License

[MIT](https://github.com/cmccomb/engx/blob/main/crates/fluidx/LICENSE)
