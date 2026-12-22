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

Run these from the workspace checkout.

| Example | Solver handoff |
| --- | --- |
| [Linkage-loaded deck](https://github.com/cmccomb/engx/blob/main/examples/linkage_loaded_deck.rs) | `linkagex` places a trolley on a `framex` deck. The deck reactions become loads on the supporting `trussx` truss. |
| [Motor-driven pump](https://github.com/cmccomb/engx/blob/main/examples/motor_driven_pump.rs) | `circuitx` armature current determines motor torque. `fluidx` discharge pressure determines pump torque. The example finds the shaft speed where they balance. |

```sh
cargo run --locked --example linkage_loaded_deck
cargo run --locked --example motor_driven_pump
```

The deck example holds its support positions fixed for each load case and
includes truss self-weight when checking force balance. The pump example
assumes an ideal fixed-displacement pump and checks electrical and hydraulic
power at the operating point.

## Reference

- [API documentation](https://docs.rs/engx)
- [Changelog](https://github.com/cmccomb/engx/blob/main/CHANGELOG.md)

Run the workspace tests with `cargo test --workspace --locked`.

## License

[MIT](https://github.com/cmccomb/engx/blob/main/LICENSE)
