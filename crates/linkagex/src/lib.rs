#![doc = include_str!("../README.md")]

mod mechanism;

pub use mechanism::{Configuration, JointId, Mechanism, Motion};

use thiserror::Error;

/// Two Cartesian coordinates, measured in the linkage's length unit.
pub type Point = [f64; 2];

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Assembly {
    /// The coupler–rocker joint lies left of the line from crank tip to ground pivot.
    Left,
    /// The coupler–rocker joint lies right of that line.
    Right,
}

#[derive(Clone, Debug, Error, PartialEq, Eq)]
pub enum LinkageError {
    #[error("{0} length must be positive and finite")]
    InvalidLength(&'static str),
    #[error("input angle must be finite")]
    InvalidAngle,
    #[error("the links cannot close at this input angle")]
    Unreachable,
    #[error("the circle constraints coincide and the pose is underdetermined")]
    Indeterminate,
    #[error("unknown joint {0:?}")]
    UnknownJoint(JointId),
    #[error("link endpoints must be distinct")]
    SameJoint,
    #[error("position or motion direction is invalid")]
    InvalidJoint,
    #[error("the seed belongs to a different joint topology")]
    IncompatibleSeed,
    #[error("the prescribed motion leaves a free or singular mechanism")]
    Underconstrained,
    #[error("link constraints did not converge")]
    NoConvergence,
    #[error("pose coordinates exceeded the numerical range")]
    NumericalRange,
}

/// Solved joint coordinates and angles of a four-bar linkage.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Pose {
    /// The crank's moving joint.
    pub crank_tip: Point,
    /// The rocker's moving joint.
    pub rocker_tip: Point,
    /// Crank-to-rocker coupler orientation, in radians from global +X.
    pub coupler_angle: f64,
    /// Rocker orientation from its ground pivot, in radians from global +X.
    pub rocker_angle: f64,
    /// Acute angle between the coupler and rocker axes, in radians.
    pub transmission_angle: f64,
}

/// A four-bar linkage with ground pivots at `[0, 0]` and `[ground, 0]`.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct FourBar {
    ground: f64,
    crank: f64,
    coupler: f64,
    rocker: f64,
}

impl FourBar {
    /// Creates a linkage using one consistent length unit.
    pub fn new(ground: f64, crank: f64, coupler: f64, rocker: f64) -> Result<Self, LinkageError> {
        for (name, length) in [
            ("ground", ground),
            ("crank", crank),
            ("coupler", coupler),
            ("rocker", rocker),
        ] {
            if !length.is_finite() || length <= 0.0 {
                return Err(LinkageError::InvalidLength(name));
            }
        }
        Ok(Self {
            ground,
            crank,
            coupler,
            rocker,
        })
    }

    /// Solves one pose for an input angle in radians, measured counterclockwise from +X.
    pub fn solve(&self, crank_angle: f64, assembly: Assembly) -> Result<Pose, LinkageError> {
        if !crank_angle.is_finite() {
            return Err(LinkageError::InvalidAngle);
        }
        let (sin, cos) = crank_angle.sin_cos();
        let crank_tip = [self.crank * cos, self.crank * sin];
        let delta = [self.ground - crank_tip[0], -crank_tip[1]];
        let distance = delta[0].hypot(delta[1]);
        if !distance.is_finite() {
            return Err(LinkageError::NumericalRange);
        }
        if distance == 0.0 {
            return Err(if self.coupler == self.rocker {
                LinkageError::Indeterminate
            } else {
                LinkageError::Unreachable
            });
        }

        // The moving rocker joint is the intersection of two circles. Work
        // in normalized lengths to avoid squaring very large or small radii.
        let scale = distance.max(self.coupler).max(self.rocker);
        let d = distance / scale;
        let r = self.coupler / scale;
        let s = self.rocker / scale;
        let tolerance = 8.0 * f64::EPSILON;
        if d < (r - s).abs() - tolerance || d > r + s + tolerance {
            return Err(LinkageError::Unreachable);
        }
        if d == 0.0 || r == 0.0 || s == 0.0 {
            return Err(LinkageError::NumericalRange);
        }
        let along = (0.5 * (d + ((r - s) / d) * (r + s))).clamp(-r, r);
        let height = ((r - along) * (r + along)).sqrt();
        let signed_height = match assembly {
            Assembly::Left => height,
            Assembly::Right => -height,
        };
        let unit = [delta[0] / distance, delta[1] / distance];
        let coupler_vector = rotate(unit, along, signed_height);
        let rocker_vector = rotate(unit, along - d, signed_height);
        if coupler_vector == [0.0; 2] || rocker_vector == [0.0; 2] {
            return Err(LinkageError::NumericalRange);
        }
        let rocker_tip = [
            crank_tip[0] + scale * coupler_vector[0],
            crank_tip[1] + scale * coupler_vector[1],
        ];
        if rocker_tip.iter().any(|value| !value.is_finite()) {
            return Err(LinkageError::NumericalRange);
        }

        let coupler_angle = coupler_vector[1].atan2(coupler_vector[0]);
        let rocker_angle = rocker_vector[1].atan2(rocker_vector[0]);
        let (sine, cosine) = (rocker_angle - coupler_angle).sin_cos();
        Ok(Pose {
            crank_tip,
            rocker_tip,
            coupler_angle,
            rocker_angle,
            transmission_angle: sine.abs().atan2(cosine.abs()),
        })
    }

    /// Solves each input angle independently on the requested assembly branch.
    pub fn sweep<'a>(
        &'a self,
        crank_angles: &'a [f64],
        assembly: Assembly,
    ) -> impl ExactSizeIterator<Item = Result<Pose, LinkageError>> + 'a {
        crank_angles
            .iter()
            .map(move |&angle| self.solve(angle, assembly))
    }
}

fn rotate(unit: Point, along: f64, perpendicular: f64) -> Point {
    [
        unit[0] * along - unit[1] * perpendicular,
        unit[1] * along + unit[0] * perpendicular,
    ]
}
