#![doc = include_str!("../README.md")]

mod analysis;
mod spatial;

pub use spatial::{BeamProperties3, Frame3, Load3, Point3};

use thiserror::Error;

/// A point in metres, expressed as global `[x, y]`.
pub type Point = [f64; 2];

/// Creates a point in metres.
pub const fn point(x: f64, y: f64) -> Point {
    [x, y]
}

/// Force and moment at a joint, expressed as global `[Fx, Fy, Mz]` in N and N·m.
pub type Load = [f64; 3];

/// Creates a force and moment at a joint.
pub const fn load(fx: f64, fy: f64, moment: f64) -> Load {
    [fx, fy, moment]
}

/// Identifies a joint in its parent frame.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash)]
pub struct JointId(usize);

/// Identifies a member in its parent frame.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash)]
pub struct MemberId(usize);

/// Global translation direction for a roller support.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Axis {
    X,
    Y,
}

/// Zero-displacement restraints for a joint.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct Support {
    pub x: bool,
    pub y: bool,
    pub rotation: bool,
}

impl Support {
    pub const FIXED: Self = Self {
        x: true,
        y: true,
        rotation: true,
    };
    pub const PINNED: Self = Self {
        rotation: false,
        ..Self::FIXED
    };

    /// Restrains translation along the given axis.
    pub const fn roller(axis: Axis) -> Self {
        Self {
            x: matches!(axis, Axis::X),
            y: matches!(axis, Axis::Y),
            rotation: false,
        }
    }

    fn restraints(self) -> [bool; 3] {
        [self.x, self.y, self.rotation]
    }
}

/// Elastic and section properties for a beam.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct BeamProperties {
    /// Young's modulus in Pa.
    pub elastic_modulus: f64,
    /// Cross-sectional area in m².
    pub area: f64,
    /// Second moment of area about local z in m⁴.
    pub inertia: f64,
}

#[derive(Clone, Debug, Error, PartialEq, Eq)]
pub enum FrameError {
    #[error("unknown joint {0:?}")]
    UnknownJoint(JointId),
    #[error("unknown member {0:?}")]
    UnknownMember(MemberId),
    #[error("{0} must be finite")]
    NonFinite(&'static str),
    #[error("{0} must be positive and finite")]
    InvalidProperty(&'static str),
    #[error("member endpoints must have a positive, finite separation")]
    InvalidLength,
    #[error("axial-only members cannot carry distributed transverse forces or moments")]
    TransverseBarLoad,
    #[error("a moment is applied to free rotation at {0:?}, which has no rotational stiffness")]
    UnsupportedMoment(JointId),
    #[error("axis reference must be finite, nonzero, and nonparallel")]
    InvalidAxes,
    #[error("an applied member load cannot be balanced by the rotational releases")]
    IncompatibleReleaseLoad,
    #[error("the frame has no joints")]
    Empty,
    #[error("the frame stiffness is singular or numerically ill-conditioned")]
    Unstable,
    #[error("assembly or solution exceeded the numerical range")]
    NumericalRange,
}

#[derive(Clone, Debug)]
struct Joint {
    position: Point,
    support: Support,
    load: Load,
}

#[derive(Clone, Debug)]
struct Member {
    joints: [JointId; 2],
    elastic_modulus: f64,
    area: f64,
    inertia: Option<f64>,
    uniform_load: [f64; 2],
}

#[derive(Clone, Debug)]
struct Results {
    displacements: Vec<[f64; 3]>,
    reactions: Vec<Load>,
    member_end_forces: Vec<[Load; 2]>,
}

/// Editable planar frame with results from its last successful analysis.
///
/// Successful edits invalidate results. A rejected edit preserves the model
/// and its results. Joint and member IDs remain stable as the model grows.
#[derive(Clone, Debug, Default)]
pub struct Frame {
    joints: Vec<Joint>,
    members: Vec<Member>,
    results: Option<Results>,
}

impl Frame {
    pub fn new() -> Self {
        Self::default()
    }

    pub fn add_joint(&mut self, position: Point) -> Result<JointId, FrameError> {
        self.add_supported_joint(position, Support::default())
    }

    pub fn add_fixed_joint(&mut self, position: Point) -> Result<JointId, FrameError> {
        self.add_supported_joint(position, Support::FIXED)
    }

    pub fn add_pinned_joint(&mut self, position: Point) -> Result<JointId, FrameError> {
        self.add_supported_joint(position, Support::PINNED)
    }

    pub fn add_roller_joint(&mut self, position: Point, axis: Axis) -> Result<JointId, FrameError> {
        self.add_supported_joint(position, Support::roller(axis))
    }

    fn add_supported_joint(
        &mut self,
        position: Point,
        support: Support,
    ) -> Result<JointId, FrameError> {
        finite(position, "joint position")?;
        let id = JointId(self.joints.len());
        self.joints.push(Joint {
            position,
            support,
            load: [0.0; 3],
        });
        self.results = None;
        Ok(id)
    }

    pub fn joint_count(&self) -> usize {
        self.joints.len()
    }

    pub fn member_count(&self) -> usize {
        self.members.len()
    }

    pub fn joint_position(&self, joint: JointId) -> Option<Point> {
        self.joints.get(joint.0).map(|joint| joint.position)
    }

    pub fn move_joint(&mut self, joint: JointId, position: Point) -> Result<(), FrameError> {
        finite(position, "joint position")?;
        self.joints
            .get(joint.0)
            .ok_or(FrameError::UnknownJoint(joint))?;
        for member in &self.members {
            let [start, end] = member.joints;
            if start == joint {
                geometry(position, self.joints[end.0].position)?;
            } else if end == joint {
                geometry(self.joints[start.0].position, position)?;
            }
        }
        self.joints[joint.0].position = position;
        self.results = None;
        Ok(())
    }

    pub fn set_support(&mut self, joint: JointId, support: Support) -> Result<(), FrameError> {
        self.joints
            .get_mut(joint.0)
            .ok_or(FrameError::UnknownJoint(joint))?
            .support = support;
        self.results = None;
        Ok(())
    }

    /// Replaces the joint's applied force and moment.
    pub fn set_load(&mut self, joint: JointId, load: Load) -> Result<(), FrameError> {
        finite(load, "joint load")?;
        self.joints
            .get_mut(joint.0)
            .ok_or(FrameError::UnknownJoint(joint))?
            .load = load;
        self.results = None;
        Ok(())
    }

    /// Adds an Euler–Bernoulli frame member oriented from `start` to `end`.
    pub fn add_member(
        &mut self,
        start: JointId,
        end: JointId,
        properties: BeamProperties,
    ) -> Result<MemberId, FrameError> {
        positive(properties.inertia, "bending inertia")?;
        self.add_element(
            start,
            end,
            properties.elastic_modulus,
            properties.area,
            Some(properties.inertia),
        )
    }

    /// Adds a pin-jointed axial member that does not transmit shear or moment.
    pub fn add_bar(
        &mut self,
        start: JointId,
        end: JointId,
        elastic_modulus: f64,
        area: f64,
    ) -> Result<MemberId, FrameError> {
        self.add_element(start, end, elastic_modulus, area, None)
    }

    fn add_element(
        &mut self,
        start: JointId,
        end: JointId,
        elastic_modulus: f64,
        area: f64,
        inertia: Option<f64>,
    ) -> Result<MemberId, FrameError> {
        positive(elastic_modulus, "elastic modulus")?;
        positive(area, "area")?;
        let start_position = self
            .joint_position(start)
            .ok_or(FrameError::UnknownJoint(start))?;
        let end_position = self
            .joint_position(end)
            .ok_or(FrameError::UnknownJoint(end))?;
        geometry(start_position, end_position)?;
        let id = MemberId(self.members.len());
        self.members.push(Member {
            joints: [start, end],
            elastic_modulus,
            area,
            inertia,
            uniform_load: [0.0; 2],
        });
        self.results = None;
        Ok(id)
    }

    /// Replaces a member's uniform load in local `[qx, qy]` in N/m.
    ///
    /// Local x points from start to end. Local y is 90° counterclockwise from x.
    pub fn set_uniform_load(&mut self, member: MemberId, load: [f64; 2]) -> Result<(), FrameError> {
        finite(load, "uniform load")?;
        let member = self
            .members
            .get_mut(member.0)
            .ok_or(FrameError::UnknownMember(member))?;
        if member.inertia.is_none() && load[1] != 0.0 {
            return Err(FrameError::TransverseBarLoad);
        }
        member.uniform_load = load;
        self.results = None;
        Ok(())
    }

    /// Solves for displacements, support reactions, and member end actions.
    pub fn evaluate(&mut self) -> Result<(), FrameError> {
        self.results = None;
        self.results = Some(analysis::solve(self)?);
        Ok(())
    }

    /// Returns global `[ux, uy, rz]` in metres and radians.
    pub fn joint_displacement(&self, joint: JointId) -> Option<[f64; 3]> {
        self.results.as_ref()?.displacements.get(joint.0).copied()
    }

    /// Returns support reactions as global `[Fx, Fy, Mz]`, with zeros on free DOFs.
    pub fn joint_reaction(&self, joint: JointId) -> Option<Load> {
        self.results.as_ref()?.reactions.get(joint.0).copied()
    }

    /// Returns axial force at midspan in N, positive in tension.
    ///
    /// With no distributed axial load, this is the force throughout the member.
    pub fn member_axial_force(&self, member: MemberId) -> Option<f64> {
        let [start, end] = self.member_end_forces(member)?;
        Some(0.5 * end[0] - 0.5 * start[0])
    }

    /// Returns local `[Fx, Fy, Mz]` at each end, in start/end order.
    ///
    /// These are the forces and moments applied to the member at its ends,
    /// including the effects of distributed loads. A bar in pure tension has
    /// negative start Fx and positive end Fx.
    pub fn member_end_forces(&self, member: MemberId) -> Option<[Load; 2]> {
        self.results
            .as_ref()?
            .member_end_forces
            .get(member.0)
            .copied()
    }
}

fn geometry(start: Point, end: Point) -> Result<(f64, f64, f64), FrameError> {
    let dx = end[0] - start[0];
    let dy = end[1] - start[1];
    let length = dx.hypot(dy);
    if !length.is_finite() || length == 0.0 {
        return Err(FrameError::InvalidLength);
    }
    Ok((length, dx / length, dy / length))
}

fn finite<const N: usize>(values: [f64; N], label: &'static str) -> Result<(), FrameError> {
    if values.iter().all(|value| value.is_finite()) {
        return Ok(());
    }
    Err(FrameError::NonFinite(label))
}

fn positive(value: f64, label: &'static str) -> Result<(), FrameError> {
    if value.is_finite() && value > 0.0 {
        return Ok(());
    }
    Err(FrameError::InvalidProperty(label))
}
