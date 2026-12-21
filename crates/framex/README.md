# framex

Linear static analysis of planar and spatial frames in SI units. Both
`Frame` and `Frame3` accept arbitrary connectivity with mixed beams and axial
bars. The planar model has two translations and one rotation per joint.
The spatial model has three translations and three rotations.

## Planar frames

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


## Spatial frames

`Frame3` supports bending about both local section axes, torsion, specified
support displacements, skew support axes, and independent moment releases
at each member end. Nodal loads and reactions use global coordinates. A beam's
local x points toward its ending joint, and its local z follows the specified
section orientation. Uniform member loads use local force components and
distributed torque.

```rust
use framex::{BeamProperties3, Frame3};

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
# Ok::<(), framex::FrameError>(())
```

The spatial solver is dense and uses small-displacement, prismatic,
Euler–Bernoulli beams with Saint-Venant torsion. Model varying sections with
multiple elements. Loads at interior points can be applied by adding a joint
there. [Frame element stiffness matrices](https://people.duke.edu/~hpgavin/cee421/frame-element.pdf)
