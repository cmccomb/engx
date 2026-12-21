# linkagex

Position analysis for planar and spatial mechanisms. Use `FourBar` for an
analytical four-bar solution or `Mechanism` for a general network of rigid
distance links and prescribed joint motion.

## Four-bar linkages

```rust
use linkagex::{Assembly, FourBar};
use std::f64::consts::FRAC_PI_2;

let linkage = FourBar::new(3.0, 1.0, 3.0, 1.0)?;
let pose = linkage.solve(FRAC_PI_2, Assembly::Left)?;

assert!((pose.rocker_tip[0] - 3.0).abs() < 1e-12);
assert!((pose.rocker_tip[1] - 1.0).abs() < 1e-12);
assert!((pose.transmission_angle - FRAC_PI_2).abs() < 1e-12);
# Ok::<(), linkagex::LinkageError>(())
```

Lengths can use any consistent unit. Angles are radians. Left and right refer
to the side of the line from the crank tip to the rocker's ground pivot.
At tangency the branches meet. Each sweep sample returns its own result,
including errors for unreachable angles and underdetermined poses.


## Multi-loop mechanisms

Use fixed position drivers, free joints, line sliders, and plane-constrained
joints. A link imposes one distance constraint. For spatial rigid bodies,
triangles and tetrahedra hold attachment points relative to one another.
Two shared points between rigid bodies define a revolute axis. Seed joint
positions near the desired assembly and use `solve_from` to follow it as
drivers move. The solver finds an isolated position solution near the seed
and checks for free or singular motion.

```rust
use linkagex::{Mechanism, Motion};

let mut mechanism = Mechanism::new();
let pin = mechanism.add_joint([0.0, 1.0, 0.0], Motion::Fixed)?;
let slider = mechanism.add_joint([3.0, 0.0, 0.0], Motion::Slider([1.0, 0.0, 0.0]))?;
mechanism.add_link(pin, slider, 2.0)?;
let pose = mechanism.solve()?;
assert!((pose.joint_position(slider).unwrap()[0] - 3.0_f64.sqrt()).abs() < 1e-9);
# Ok::<(), linkagex::LinkageError>(())
```
