[![crates.io](https://img.shields.io/crates/v/engx.svg)](https://crates.io/crates/engx)
[![docs.rs](https://docs.rs/engx/badge.svg)](https://docs.rs/engx)

# engx

Run structural, circuit, mechanism, and hydraulic analyses from one Rust dependency. Each solver keeps its original API.

Rust **1.87+**.

## Quick start

```toml
[dependencies]
engx = "0.1"
```

```rust
use engx::framex::{load, point, Axis, Frame};

fn main() -> Result<(), engx::framex::FrameError> {
    let mut truss = Frame::new();
    let pin = truss.add_pinned_joint(point(0.0, 0.0))?;
    let roller = truss.add_roller_joint(point(4.0, 0.0), Axis::Y)?;
    let apex = truss.add_joint(point(2.0, 2.0))?;
    truss.add_bar(pin, roller, 200e9, 0.01)?;
    let left = truss.add_bar(pin, apex, 200e9, 0.01)?;
    truss.add_bar(apex, roller, 200e9, 0.01)?;
    truss.set_load(apex, load(0.0, -1_000.0, 0.0))?;
    truss.evaluate()?;

    assert!(truss.member_axial_force(left).unwrap() < 0.0);
    assert!((truss.joint_reaction(pin).unwrap()[1] - 500.0).abs() < 1e-9);
    Ok(())
}
```

## Capabilities

| Crate | Analysis | Source |
| --- | --- | --- |
| [trussx](https://crates.io/crates/trussx) | 3D pin-jointed truss analysis and design | [cmccomb/trussx](https://github.com/cmccomb/trussx) |
| [framex](https://crates.io/crates/framex) | Linear 2D and 3D frames, trusses, and mixed beam–bar models | [crates/framex](https://github.com/cmccomb/engx/tree/main/crates/framex) |
| [circuitx](https://crates.io/crates/circuitx) | Linear DC and AC networks with RLC branches and controlled sources | [crates/circuitx](https://github.com/cmccomb/engx/tree/main/crates/circuitx) |
| [linkagex](https://crates.io/crates/linkagex) | Planar and spatial multi-loop linkage closure and four-bar sweeps | [crates/linkagex](https://github.com/cmccomb/engx/tree/main/crates/linkagex) |
| [fluidx](https://crates.io/crates/fluidx) | Steady incompressible pipe networks with elevation, pumps, and nonlinear losses | [crates/fluidx](https://github.com/cmccomb/engx/tree/main/crates/fluidx) |

`trussx` uses the `framex` spatial bar solver internally. It assembles nodal
loads including self-weight and computes mass, stresses, and design checks.

## Examples

Run these from the workspace checkout or the unpacked crates.io package.
The package includes the Rust source and walkthrough for each example.

| Walkthrough | Solver handoff | Rust source |
| --- | --- | --- |
| [Linkage-loaded deck](https://github.com/cmccomb/engx/blob/main/examples/linkage_loaded_deck.md) | Follow a moving load from a linkage to a beam deck to its supporting truss. | [linkage_loaded_deck.rs](https://github.com/cmccomb/engx/blob/main/examples/linkage_loaded_deck.rs) |
| [Motor-driven pump](https://github.com/cmccomb/engx/blob/main/examples/motor_driven_pump.md) | Find the shaft speed where circuit-derived motor torque balances the hydraulic load. | [motor_driven_pump.rs](https://github.com/cmccomb/engx/blob/main/examples/motor_driven_pump.rs) |
| [Resistive flow heater](https://github.com/cmccomb/engx/blob/main/examples/resistive_flow_heater.md) | Use circuit power and pipe-network flows to calculate heated and mixed outlet temperatures. | [resistive_flow_heater.rs](https://github.com/cmccomb/engx/blob/main/examples/resistive_flow_heater.rs) |

The walkthroughs include ASCII diagrams, solver inputs and outputs, worked
calculations, and a guide to the printed results.

```sh
cargo run --locked --example linkage_loaded_deck
cargo run --locked --example motor_driven_pump
cargo run --locked --example resistive_flow_heater
```

## Reference

- [API documentation](https://docs.rs/engx)
- [Changelog](https://github.com/cmccomb/engx/blob/main/CHANGELOG.md)

Run the workspace tests with `cargo test --workspace --locked`.

## License

[MIT](https://github.com/cmccomb/engx/blob/main/LICENSE)
