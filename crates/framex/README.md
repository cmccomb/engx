[![crates.io](https://img.shields.io/crates/v/framex.svg)](https://crates.io/crates/framex)
[![docs.rs](https://docs.rs/framex/badge.svg)](https://docs.rs/framex)

# framex

Linear static analysis of planar and spatial frames, beams, and trusses.

Rust **1.87+**.

## Quick start

```toml
[dependencies]
framex = "0.1"
```

```rust
use framex::{load, point, BeamProperties, Frame};

fn main() -> Result<(), framex::FrameError> {
    let mut frame = Frame::new();
    let root = frame.add_fixed_joint(point(0.0, 0.0))?;
    let tip = frame.add_joint(point(3.0, 0.0))?;
    let beam = frame.add_member(root, tip, BeamProperties {
        elastic_modulus: 200e9,
        area: 0.01,
        inertia: 8e-6,
    })?;
    frame.set_load(tip, load(0.0, -2_000.0, 0.0))?;
    frame.evaluate()?;

    let [_, tip_y, _] = frame.joint_displacement(tip).unwrap();
    let [_, _, root_moment] = frame.joint_reaction(root).unwrap();
    let [start, _end] = frame.member_end_forces(beam).unwrap();
    assert!((tip_y - (-0.01125)).abs() < 1e-12);
    assert!((root_moment - 6_000.0).abs() < 1e-8);
    assert!((start[2] - root_moment).abs() < 1e-8);
    Ok(())
}
```

## Capabilities

- Mix Euler–Bernoulli beams and axial bars with arbitrary connectivity. Use
  `Frame` for two translations and one rotation per joint, or `Frame3` for
  three translations and three rotations.
- Use fixed, pinned, roller, or custom restraints. `Frame3` adds skew support
  axes, prescribed displacements, and independent end-moment releases.
- Apply nodal loads in global axes and uniform member loads in local axes.
  `Frame3` handles biaxial bending and Saint-Venant torsion.
- Recover displacements, support reactions, and member end actions. Member
  local x runs from start to end. In `Frame3`, the section reference sets
  local z. Positive planar moments act counterclockwise.

Use SI units and apply self-weight as an explicit load. The dense solver
assumes small displacements and linear elastic prismatic members. Add
joints for point loads or section changes along a span.

## Examples

The spatial cantilever combines vertical bending with torsion.

```rust
use framex::{BeamProperties3, Frame3};

fn main() -> Result<(), framex::FrameError> {
    let mut frame = Frame3::new();
    let base = frame.add_fixed_joint([0.0, 0.0, 0.0])?;
    let tip = frame.add_joint([2.0, 0.0, 0.0])?;
    let member = frame.add_member(base, tip, BeamProperties3 {
        elastic_modulus: 200e9,
        shear_modulus: 80e9,
        area: 0.01,
        inertia_y: 4e-6,
        inertia_z: 8e-6,
        torsion_constant: 1e-6,
    }, [0.0, 0.0, 1.0])?;
    frame.set_load(tip, [0.0, 0.0, -1_000.0, 200.0, 0.0, 0.0])?;
    frame.evaluate()?;

    let [_, _, vertical, twist, _, _] = frame.joint_displacement(tip).unwrap();
    assert!(vertical < 0.0 && twist > 0.0);
    assert!((frame.member_end_forces(member).unwrap()[0][3] + 200.0).abs() < 1e-9);
    Ok(())
}
```

The engx moving-trolley example sends framex deck reactions to trussx. [Example source](https://github.com/cmccomb/engx/blob/main/examples/linkage_loaded_deck.rs)

## Reference

- [API documentation](https://docs.rs/framex)
- [Source](https://github.com/cmccomb/engx/tree/main/crates/framex)
- [engx workspace](https://github.com/cmccomb/engx)
- [Frame element stiffness matrices](https://people.duke.edu/~hpgavin/cee421/frame-element.pdf)

## License

[MIT](https://github.com/cmccomb/engx/blob/main/crates/framex/LICENSE)
