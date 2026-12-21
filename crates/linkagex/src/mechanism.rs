use nalgebra::{DMatrix, DVector, Vector3};

use crate::LinkageError;

/// Identifies a joint in a mechanism.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash)]
pub struct JointId(usize);

/// Motion subspace through a joint's reference point.
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum Motion {
    Fixed,
    Free,
    /// Translation along a line in the given direction.
    Slider([f64; 3]),
    /// Translation in the plane perpendicular to the given normal.
    Plane([f64; 3]),
}

#[derive(Clone, Debug)]
struct Joint {
    reference: Vector3<f64>,
    basis: Vec<Vector3<f64>>,
}

#[derive(Clone, Copy, Debug)]
struct Link {
    start: JointId,
    end: JointId,
    length: f64,
}

/// Solved Cartesian joint positions. Use this as a continuation seed to
/// track assembly across driver or reference-position changes.
#[derive(Clone, Debug)]
pub struct Configuration {
    positions: Vec<Vector3<f64>>,
}

impl Configuration {
    pub fn joint_position(&self, joint: JointId) -> Option<[f64; 3]> {
        self.positions.get(joint.0).copied().map(Into::into)
    }
}

/// Multi-loop planar or spatial kinematic closure using rigid distance
/// links and joint motion constraints.
///
/// Shared endpoints act as spherical joints in space. Rigid triangles or
/// tetrahedra model links with multiple attachment points. Sharing two
/// points between rigid bodies models a revolute axis. Fixed joint references
/// prescribe positions, and line/plane constraints provide slider motion.
#[derive(Clone, Debug, Default)]
pub struct Mechanism {
    joints: Vec<Joint>,
    links: Vec<Link>,
}

impl Mechanism {
    pub fn new() -> Self {
        Self::default()
    }

    /// Adds a joint at a reference point, which is also its default seed.
    pub fn add_joint(
        &mut self,
        reference: [f64; 3],
        motion: Motion,
    ) -> Result<JointId, LinkageError> {
        let reference = position(reference)?;
        let basis = match motion {
            Motion::Fixed => vec![],
            Motion::Free => vec![Vector3::x(), Vector3::y(), Vector3::z()],
            Motion::Slider(direction) => vec![unit(direction)?],
            Motion::Plane(normal) => {
                let normal = unit(normal)?;
                let reference = if normal[0].abs() < 0.9 {
                    Vector3::x()
                } else {
                    Vector3::y()
                };
                let x = normal.cross(&reference).normalize();
                vec![x, normal.cross(&x)]
            }
        };
        let id = JointId(self.joints.len());
        self.joints.push(Joint { reference, basis });
        Ok(id)
    }

    /// Moves a fixed driver or changes where a joint's motion subspace lies.
    pub fn set_reference(
        &mut self,
        joint: JointId,
        reference: [f64; 3],
    ) -> Result<(), LinkageError> {
        self.joints
            .get_mut(joint.0)
            .ok_or(LinkageError::UnknownJoint(joint))?
            .reference = position(reference)?;
        Ok(())
    }

    /// Constrains the distance between two joints to a prescribed rigid length.
    pub fn add_link(
        &mut self,
        start: JointId,
        end: JointId,
        length: f64,
    ) -> Result<(), LinkageError> {
        for joint in [start, end] {
            if joint.0 >= self.joints.len() {
                return Err(LinkageError::UnknownJoint(joint));
            }
        }
        if start == end {
            return Err(LinkageError::SameJoint);
        }
        if !length.is_finite() || length <= 0.0 {
            return Err(LinkageError::InvalidLength("link"));
        }
        self.links.push(Link { start, end, length });
        Ok(())
    }

    /// Solves from the joint reference points.
    pub fn solve(&self) -> Result<Configuration, LinkageError> {
        self.close(None)
    }

    /// Solves using the previous position projected onto the current motion
    /// subspaces. A seed selects the local assembly branch.
    pub fn solve_from(&self, seed: &Configuration) -> Result<Configuration, LinkageError> {
        if seed.positions.len() != self.joints.len() {
            return Err(LinkageError::IncompatibleSeed);
        }
        self.close(Some(seed))
    }

    fn close(&self, seed: Option<&Configuration>) -> Result<Configuration, LinkageError> {
        let mut offsets = Vec::with_capacity(self.joints.len() + 1);
        offsets.push(0);
        let mut values = Vec::new();
        for (i, joint) in self.joints.iter().enumerate() {
            let reference = seed.map_or(joint.reference, |s| s.positions[i]);
            values.extend(
                joint
                    .basis
                    .iter()
                    .map(|axis| axis.dot(&(reference - joint.reference))),
            );
            offsets.push(values.len());
        }
        let mut values = DVector::from_vec(values);
        if values.len() > self.links.len() {
            return Err(LinkageError::Underconstrained);
        }
        for _ in 0..100 {
            let pose = self.pose(&values, &offsets)?;
            let (residual, jacobian) = self.linearize(&pose, &offsets, values.len())?;
            let error = residual.amax();
            if values.is_empty() {
                return if error <= 1e-10 {
                    Ok(pose)
                } else {
                    Err(LinkageError::NoConvergence)
                };
            }
            let svd = jacobian
                .try_svd(true, true, f64::EPSILON, 1_000)
                .ok_or(LinkageError::NoConvergence)?;
            let cutoff = 1e-12 * svd.singular_values.amax();
            if error <= 1e-10 {
                return if svd.singular_values.iter().any(|&value| value <= cutoff) {
                    Err(LinkageError::Underconstrained)
                } else {
                    Ok(pose)
                };
            }
            let objective = residual.norm();
            let delta = svd
                .solve(&(-residual), cutoff)
                .map_err(|_| LinkageError::NoConvergence)?;
            let mut accepted = false;
            let mut step = 1.0;
            for _ in 0..25 {
                let candidate = &values + step * &delta;
                match self
                    .pose(&candidate, &offsets)
                    .and_then(|next| self.linearize(&next, &offsets, values.len()))
                {
                    Ok((residual, _)) if residual.norm() < objective => {
                        values = candidate;
                        accepted = true;
                        break;
                    }
                    Ok(_) | Err(LinkageError::NumericalRange) => {}
                    Err(error) => return Err(error),
                }
                step *= 0.5;
            }
            if !accepted {
                return Err(LinkageError::NoConvergence);
            }
        }
        Err(LinkageError::NoConvergence)
    }

    fn pose(
        &self,
        values: &DVector<f64>,
        offsets: &[usize],
    ) -> Result<Configuration, LinkageError> {
        let mut positions = Vec::with_capacity(self.joints.len());
        for (index, joint) in self.joints.iter().enumerate() {
            let mut position = joint.reference;
            for (variable, basis) in joint.basis.iter().enumerate() {
                position += basis * values[offsets[index] + variable];
            }
            if position.iter().any(|v| !v.is_finite()) {
                return Err(LinkageError::NumericalRange);
            }
            positions.push(position);
        }
        Ok(Configuration { positions })
    }

    fn linearize(
        &self,
        pose: &Configuration,
        offsets: &[usize],
        variables: usize,
    ) -> Result<(DVector<f64>, DMatrix<f64>), LinkageError> {
        let mut residual = DVector::zeros(self.links.len());
        let mut jacobian = DMatrix::zeros(self.links.len(), variables);
        for (row, link) in self.links.iter().enumerate() {
            let (a, b) = (link.start.0, link.end.0);
            let d = pose.positions[b] - pose.positions[a];
            let span = d[0].hypot(d[1]).hypot(d[2]);
            residual[row] = (span - link.length) / link.length;
            if !residual[row].is_finite() {
                return Err(LinkageError::NumericalRange);
            }
            if span == 0.0 {
                // There is no local direction in which to grow this link.
                // Other equations may still move the joint off this seed.
                continue;
            }
            let axis = d / span;
            for (joint, sign) in [(a, -1.0), (b, 1.0)] {
                for (index, basis) in self.joints[joint].basis.iter().enumerate() {
                    let value = sign * axis.dot(basis) / link.length;
                    if !value.is_finite() {
                        return Err(LinkageError::NumericalRange);
                    }
                    jacobian[(row, offsets[joint] + index)] = value;
                }
            }
        }
        Ok((residual, jacobian))
    }
}

fn position(value: [f64; 3]) -> Result<Vector3<f64>, LinkageError> {
    if value.iter().any(|v| !v.is_finite()) {
        return Err(LinkageError::InvalidJoint);
    }
    Ok(Vector3::from(value))
}

fn unit(value: [f64; 3]) -> Result<Vector3<f64>, LinkageError> {
    let v = position(value)?;
    let length = v[0].hypot(v[1]).hypot(v[2]);
    if !length.is_finite() || length == 0.0 {
        return Err(LinkageError::InvalidJoint);
    }
    Ok(v / length)
}
