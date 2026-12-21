# engx

Rust libraries for engineering analysis. Depend on a solver crate directly or
use `engx` to import multiple solvers from one dependency.

| Crate | Analysis |
| --- | --- |
| [framex](crates/framex/README.md) | Linear 2D beams, frames, trusses, and mixed beam–bar models |
| [trussx](https://crates.io/crates/trussx) | 3D pin-jointed truss analysis and design |
| [circuitx](crates/circuitx/README.md) | Linear DC circuits with ideal voltage and current sources |
| [linkagex](crates/linkagex/README.md) | Planar four-bar linkage positions and angle sweeps |
| [fluidx](crates/fluidx/README.md) | Linear steady incompressible pipe networks |

## Local use

Point Cargo at this checkout to use all five crates through `engx`.

```toml
[dependencies]
engx = { path = "../engx" }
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

## Planar truss integration

In `framex`, member type governs load transfer and joint supports govern
restraint. An axial bar transfers only force along its axis. A pinned or
roller support restrains the specified joint translations, and `Support`
also allows explicit rotational restraint. A joint connected only to bars
has no active rotation unless a rotational support takes an applied moment.

The parity test compares planar bar models with the published `trussx`
0.3 API, including both displacement components, reactions, and signed
member axial forces. The eventual `trussx` adapter can lower strictly planar,
out-of-plane-restrained trusses into `Frame` and map the results back by joint
and member ID. The adapter would pass resolved nodal loads, including
self-weight, and preserve `trussx` material, buckling, and design calculations.
Spatial truss analysis continues to require a 3D solver.
