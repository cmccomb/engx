#![doc = include_str!("../README.md")]

mod analysis;

use circuitx::CircuitError;
use thiserror::Error;

/// Identifies a junction in its parent network.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash)]
pub struct JunctionId(usize);

/// Identifies a pipe in its parent network.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash)]
pub struct PipeId(usize);

/// Pipe pressure drop and volumetric flow, positive from start to end.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct PipeResult {
    /// Start pressure minus end pressure, in Pa.
    pub pressure_drop: f64,
    /// Volumetric flow rate in m³/s.
    pub flow: f64,
}

#[derive(Clone, Debug, Error, PartialEq, Eq)]
pub enum FluidError {
    #[error("unknown junction {0:?}")]
    UnknownJunction(JunctionId),
    #[error("unknown pipe {0:?}")]
    UnknownPipe(PipeId),
    #[error("pipe endpoints must be distinct")]
    SameJunction,
    #[error(
        "pressure loss coefficients must be finite, nonnegative, and provide a positive resistance"
    )]
    InvalidResistance,
    #[error("{0} must be finite")]
    NonFinite(&'static str),
    #[error("{0} must be positive and finite")]
    InvalidProperty(&'static str),
    #[error("the network is singular or ill-conditioned; check that each group of connected junctions has a fixed pressure")]
    Singular,
    #[error("assembly or solution exceeded the numerical range")]
    NumericalRange,
    #[error("network solve did not converge")]
    NoConvergence,
    #[error("network assembly failed: {0}")]
    Assembly(CircuitError),
}

#[derive(Clone, Copy, Debug, Default)]
struct Junction {
    pressure: Option<f64>,
    injection: f64,
    elevation: f64,
}

#[derive(Clone, Copy, Debug)]
struct Pipe {
    start: JunctionId,
    end: JunctionId,
    loss: PipeLoss,
    pressure_rise: f64,
}

#[derive(Clone, Debug)]
struct Results {
    pressure: Vec<f64>,
    reservoir_flow: Vec<Option<f64>>,
    pipes: Vec<PipeResult>,
}

/// Loss law `drop = linear * Q + quadratic * Q * abs(Q)`.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct PipeLoss {
    /// Linear coefficient in Pa·s/m³.
    pub linear: f64,
    /// Quadratic coefficient in Pa·s²/m⁶.
    pub quadratic: f64,
}

/// Editable network of steady hydraulic links with pressure and flow boundaries.
#[derive(Clone, Debug)]
pub struct PipeNetwork {
    junctions: Vec<Junction>,
    pipes: Vec<Pipe>,
    results: Option<Results>,
    density: f64,
    gravity: f64,
}

impl Default for PipeNetwork {
    fn default() -> Self {
        Self {
            junctions: Vec::new(),
            pipes: Vec::new(),
            results: None,
            density: 1_000.0,
            gravity: 9.80665,
        }
    }
}

impl PipeNetwork {
    pub fn new() -> Self {
        Self::default()
    }

    pub fn add_junction(&mut self) -> JunctionId {
        let id = JunctionId(self.junctions.len());
        self.junctions.push(Junction::default());
        self.results = None;
        id
    }

    /// Adds an oriented pipe with linear resistance in Pa·s/m³.
    pub fn add_pipe(
        &mut self,
        start: JunctionId,
        end: JunctionId,
        resistance: f64,
    ) -> Result<PipeId, FluidError> {
        validate_resistance(resistance)?;
        self.add_loss_pipe(
            start,
            end,
            PipeLoss {
                linear: resistance,
                quadratic: 0.0,
            },
        )
    }

    /// Adds a link with linear and/or quadratic pressure losses.
    pub fn add_loss_pipe(
        &mut self,
        start: JunctionId,
        end: JunctionId,
        loss: PipeLoss,
    ) -> Result<PipeId, FluidError> {
        for junction in [start, end] {
            if junction.0 >= self.junctions.len() {
                return Err(FluidError::UnknownJunction(junction));
            }
        }
        if start == end {
            return Err(FluidError::SameJunction);
        }
        if !loss.linear.is_finite()
            || !loss.quadratic.is_finite()
            || loss.linear < 0.0
            || loss.quadratic < 0.0
            || (loss.linear == 0.0 && loss.quadratic == 0.0)
        {
            return Err(FluidError::InvalidResistance);
        }
        let id = PipeId(self.pipes.len());
        self.pipes.push(Pipe {
            start,
            end,
            loss,
            pressure_rise: 0.0,
        });
        self.results = None;
        Ok(id)
    }

    /// Sets a constant pressure rise in Pa acting from start to end.
    pub fn set_pressure_rise(&mut self, pipe: PipeId, rise: f64) -> Result<(), FluidError> {
        if !rise.is_finite() {
            return Err(FluidError::NonFinite("pressure rise"));
        }
        self.pipes
            .get_mut(pipe.0)
            .ok_or(FluidError::UnknownPipe(pipe))?
            .pressure_rise = rise;
        self.results = None;
        Ok(())
    }

    /// Sets a junction's elevation in metres above a common datum.
    pub fn set_elevation(
        &mut self,
        junction: JunctionId,
        elevation: f64,
    ) -> Result<(), FluidError> {
        if !elevation.is_finite() {
            return Err(FluidError::NonFinite("elevation"));
        }
        self.junctions
            .get_mut(junction.0)
            .ok_or(FluidError::UnknownJunction(junction))?
            .elevation = elevation;
        self.results = None;
        Ok(())
    }

    /// Sets density (kg/m³) and gravitational acceleration (m/s²).
    pub fn set_hydrostatics(&mut self, density: f64, gravity: f64) -> Result<(), FluidError> {
        if !density.is_finite() || density <= 0.0 {
            return Err(FluidError::InvalidProperty("density"));
        }
        if !gravity.is_finite() || gravity < 0.0 || !(density * gravity).is_finite() {
            return Err(FluidError::InvalidProperty("gravitational acceleration"));
        }
        self.density = density;
        self.gravity = gravity;
        self.results = None;
        Ok(())
    }

    /// Sets or clears an imposed junction pressure in Pa.
    pub fn set_pressure(
        &mut self,
        junction: JunctionId,
        pressure: Option<f64>,
    ) -> Result<(), FluidError> {
        if pressure.is_some_and(|value| !value.is_finite()) {
            return Err(FluidError::NonFinite("pressure"));
        }
        self.junctions
            .get_mut(junction.0)
            .ok_or(FluidError::UnknownJunction(junction))?
            .pressure = pressure;
        self.results = None;
        Ok(())
    }

    /// Sets imposed volumetric flow in m³/s. Positive values supply the junction.
    pub fn set_injection(&mut self, junction: JunctionId, flow: f64) -> Result<(), FluidError> {
        if !flow.is_finite() {
            return Err(FluidError::NonFinite("flow"));
        }
        self.junctions
            .get_mut(junction.0)
            .ok_or(FluidError::UnknownJunction(junction))?
            .injection = flow;
        self.results = None;
        Ok(())
    }

    /// Solves junction continuity and pipe pressure losses.
    pub fn evaluate(&mut self) -> Result<(), FluidError> {
        self.results = None;
        self.results = Some(analysis::solve(self)?);
        Ok(())
    }

    pub fn junction_pressure(&self, junction: JunctionId) -> Option<f64> {
        self.results.as_ref()?.pressure.get(junction.0).copied()
    }

    /// Flow into the network from an imposed-pressure boundary, in m³/s.
    ///
    /// Returns `None` for a junction without an imposed pressure or a solved result.
    pub fn reservoir_flow(&self, junction: JunctionId) -> Option<f64> {
        self.results
            .as_ref()?
            .reservoir_flow
            .get(junction.0)
            .copied()
            .flatten()
    }

    pub fn pipe_result(&self, pipe: PipeId) -> Option<PipeResult> {
        self.results.as_ref()?.pipes.get(pipe.0).copied()
    }
}

/// Hagen–Poiseuille resistance for fully developed laminar flow in a circular pipe.
///
/// Use dynamic viscosity in Pa·s and length and diameter in metres. The result
/// is in Pa·s/m³. The model assumes the supplied geometry and flow are laminar.
pub fn laminar_pipe_resistance(
    viscosity: f64,
    length: f64,
    diameter: f64,
) -> Result<f64, FluidError> {
    for (name, value) in [
        ("viscosity", viscosity),
        ("length", length),
        ("diameter", diameter),
    ] {
        if !value.is_finite() || value <= 0.0 {
            return Err(FluidError::InvalidProperty(name));
        }
    }
    let resistance = (128.0 / std::f64::consts::PI) * viscosity * length / diameter.powi(4);
    validate_resistance(resistance)?;
    Ok(resistance)
}

fn validate_resistance(value: f64) -> Result<(), FluidError> {
    if value.is_finite() && value > 0.0 && value.recip().is_finite() {
        return Ok(());
    }
    Err(FluidError::InvalidResistance)
}

/// Builds a quadratic Darcy–Weisbach loss with an imposed Darcy friction
/// factor and terminal minor-loss coefficient. Length and diameter are in m,
/// density is in kg/m³, and both loss coefficients are dimensionless.
pub fn darcy_pipe_loss(
    density: f64,
    length: f64,
    diameter: f64,
    friction: f64,
    minor_loss: f64,
) -> Result<PipeLoss, FluidError> {
    for (name, value) in [
        ("density", density),
        ("length", length),
        ("diameter", diameter),
    ] {
        if !value.is_finite() || value <= 0.0 {
            return Err(FluidError::InvalidProperty(name));
        }
    }
    let area = std::f64::consts::PI * diameter * diameter / 4.0;
    let quadratic = (friction * length / diameter + minor_loss) * density / (2.0 * area * area);
    if !friction.is_finite()
        || friction < 0.0
        || !minor_loss.is_finite()
        || minor_loss < 0.0
        || !quadratic.is_finite()
        || quadratic <= 0.0
    {
        return Err(FluidError::InvalidResistance);
    }
    Ok(PipeLoss {
        linear: 0.0,
        quadratic,
    })
}
