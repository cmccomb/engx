[![crates.io](https://img.shields.io/crates/v/engx.svg)](https://crates.io/crates/engx)
[![docs.rs](https://docs.rs/engx/badge.svg)](https://docs.rs/engx)

# engx

Run structural, circuit, mechanism, hydraulic, and thermal analyses from one Rust dependency. Each solver keeps its original API.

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
| [framex](https://crates.io/crates/framex) | Linear 2D and 3D frames, trusses, and mixed beam–bar models | [cmccomb/framex](https://github.com/cmccomb/framex) |
| [circuitx](https://crates.io/crates/circuitx) | Linear DC and AC networks with RLC branches and controlled sources | [cmccomb/circuitx](https://github.com/cmccomb/circuitx) |
| [linkagex](https://crates.io/crates/linkagex) | Planar and spatial multi-loop linkage closure and four-bar sweeps | [cmccomb/linkagex](https://github.com/cmccomb/linkagex) |
| [thermalx](https://github.com/cmccomb/thermalx) | Steady and transient lumped heat transfer | [cmccomb/thermalx](https://github.com/cmccomb/thermalx) |
| [structural-shapes](https://crates.io/crates/structural-shapes) | Structural section properties and an AISC catalog | [cmccomb/structural-shapes](https://github.com/cmccomb/structural-shapes) |
| [fluidx](https://crates.io/crates/fluidx) | Steady incompressible pipe networks with elevation, pumps, and nonlinear losses | [cmccomb/fluidx](https://github.com/cmccomb/fluidx) |

`trussx` uses the `framex` spatial bar solver internally. It assembles nodal
loads including self-weight and computes mass, stresses, and design checks.

## Cookbook

The [EngX cookbook](COOKBOOK.md) links standalone recipes and shows how to
compose them. The integrated recipes run from a checkout of this repository.

| Recipe | What it solves |
| --- | --- |
| [Linkage-loaded deck](examples/linkage_loaded_deck.md) | Use an AISC cross-section to predict deck bending and transfer reactions from a moving load to its supporting truss. |
| [Motor-driven pump](examples/motor_driven_pump.md) | Find where circuit-derived motor torque balances hydraulic load. |
| [Resistive flow heater](examples/resistive_flow_heater.md) | Use circuit power and pipe flows to predict element heating, coolant temperature, and warm-up. |

## Reference

- [API documentation](https://docs.rs/engx)
- [Changelog](https://github.com/cmccomb/engx/blob/main/CHANGELOG.md)

Run the umbrella tests with `cargo test --locked`.

## License

[MIT](https://github.com/cmccomb/engx/blob/main/LICENSE)
