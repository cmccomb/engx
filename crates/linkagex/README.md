[![crates.io](https://img.shields.io/crates/v/linkagex.svg)](https://crates.io/crates/linkagex)
[![docs.rs](https://docs.rs/linkagex/badge.svg)](https://docs.rs/linkagex)

# linkagex

Position analysis of planar and spatial rigid-link mechanisms.

Rust **1.87+**.

## Quick start

```toml
[dependencies]
linkagex = "0.1"
```

```rust
use linkagex::{Assembly, FourBar};
use std::f64::consts::FRAC_PI_2;

fn main() -> Result<(), linkagex::LinkageError> {
    let linkage = FourBar::new(3.0, 1.0, 3.0, 1.0)?;
    let pose = linkage.solve(FRAC_PI_2, Assembly::Left)?;

    assert!((pose.rocker_tip[0] - 3.0).abs() < 1e-12);
    assert!((pose.rocker_tip[1] - 1.0).abs() < 1e-12);
    assert!((pose.transmission_angle - FRAC_PI_2).abs() < 1e-12);
    Ok(())
}
```

## Capabilities

- Solve either assembly branch of a `FourBar` for one crank angle or a sweep.
  Each pose reports joint positions, link angles, and transmission angle.
- Use `Mechanism` for multi-loop closure with fixed drivers, free joints,
  line sliders, and plane constraints. Shared endpoints act as spherical
  joints. Two shared points between rigid bodies define a revolute axis.
- Use `solve_from` to track an assembly as drivers move. Seed joint
  positions near the desired assembly. The numerical solve finds an
  isolated position solution and detects free or singular motion.

Use consistent length units and radians. The four-bar assembly names refer
to either side of the line from the crank tip to the rocker ground pivot.
The branches meet at tangency. Sweep results report reachability and
indeterminacy for each sample.

## Examples

This slider example finds the positive-x pose for a driven pin.

```rust
use linkagex::{Mechanism, Motion};

fn main() -> Result<(), linkagex::LinkageError> {
    let mut mechanism = Mechanism::new();
    let pin = mechanism.add_joint([0.0, 1.0, 0.0], Motion::Fixed)?;
    let slider = mechanism.add_joint([3.0, 0.0, 0.0], Motion::Slider([1.0, 0.0, 0.0]))?;
    mechanism.add_link(pin, slider, 2.0)?;
    let pose = mechanism.solve()?;
    assert!((pose.joint_position(slider).unwrap()[0] - 3.0_f64.sqrt()).abs() < 1e-9);
    Ok(())
}
```

The engx moving-trolley example uses a four-bar pose to place a load on a deck. [Example source](https://github.com/cmccomb/engx/blob/main/examples/linkage_loaded_deck.rs)

## Reference

- [API documentation](https://docs.rs/linkagex)
- [Source](https://github.com/cmccomb/engx/tree/main/crates/linkagex)
- [engx workspace](https://github.com/cmccomb/engx)

## License

[MIT](https://github.com/cmccomb/engx/blob/main/crates/linkagex/LICENSE)
