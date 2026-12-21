# engx

`engx` is an umbrella crate for engineering analysis in Rust. It re-exports
`trussx`, `framex`, `circuitx`, `linkagex`, and `fluidx` under their original
names. You can also depend on any solver individually.
[Umbrella crate on crates.io](https://crates.io/crates/engx) · [API documentation](https://docs.rs/engx)

| Crate | Analysis | Source |
| --- | --- | --- |
| [trussx](https://crates.io/crates/trussx) | 3D pin-jointed truss analysis and design | [cmccomb/trussx](https://github.com/cmccomb/trussx) |
| [framex](https://crates.io/crates/framex) | Linear 2D and 3D frames, trusses, and mixed beam–bar models | [crates/framex](https://github.com/cmccomb/engx/tree/main/crates/framex) |
| [circuitx](https://crates.io/crates/circuitx) | Linear DC and AC networks with RLC branches and controlled sources | [crates/circuitx](https://github.com/cmccomb/engx/tree/main/crates/circuitx) |
| [linkagex](https://crates.io/crates/linkagex) | Planar and spatial multi-loop linkage closure and four-bar sweeps | [crates/linkagex](https://github.com/cmccomb/engx/tree/main/crates/linkagex) |
| [fluidx](https://crates.io/crates/fluidx) | Steady incompressible pipe networks with elevation, pumps, and nonlinear losses | [crates/fluidx](https://github.com/cmccomb/engx/tree/main/crates/fluidx) |

## Usage

Use all five crates through one dependency.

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

## Truss integration

In `framex`, member type governs load transfer and joint supports govern
restraint. An axial bar transfers only force along its axis. Supports set
the joint's constrained directions. An unrestrained rotation that transmits
no moment is omitted from the solve.

Trussx 0.3.1 uses `Frame3` internally for its linear axial solve. Trussx
supplies geometry, restraints, material stiffness, and nodal loads including
self-weight. It retains its own mass, stress, buckling, and design
calculations. The parity suites compare both planar and spatial trusses
against published trussx 0.3.0.


## Workspace tests

The workspace requires Rust 1.87 or newer. Run the solver tests and umbrella
examples from the checkout.

```sh
cargo test --workspace --locked
```
