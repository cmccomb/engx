# linkagex

Position analysis for planar four-bar mechanisms. Solve either assembly branch
for a crank angle or sweep a series of angles. A pose gives moving joint
coordinates, link orientations, and the acute transmission angle.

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
