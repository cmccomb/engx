# framex

Linear static analysis of 2D frames in SI units. Joints have two translations
and one rotation. Members can be Euler–Bernoulli beams or axial-only bars.
Use fixed, pinned, roller, or custom zero-displacement supports.

```rust
use framex::{load, point, BeamProperties, Frame};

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
# Ok::<(), framex::FrameError>(())
```

Nodal forces and moments use global axes. Uniform member loads and member end
forces use local axes, with the local x axis pointing from the first joint to
the second. Positive moments are counterclockwise. Apply self-weight
explicitly as a load if needed. Each solve uses small-displacement,
linear-elastic elements with rigid beam-to-joint connections.
