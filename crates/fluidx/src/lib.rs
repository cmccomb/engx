#![doc = include_str!("../README.md")]

use circuitx::{BranchId, Circuit, CircuitError};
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
    #[error("pipe endpoints must be distinct")]
    SameJunction,
    #[error("hydraulic resistance and conductance must be positive and finite")]
    InvalidResistance,
    #[error("{0} must be finite")]
    NonFinite(&'static str),
    #[error("{0} must be positive and finite")]
    InvalidProperty(&'static str),
    #[error("the network is singular or ill-conditioned; check that each group of connected junctions has a fixed pressure")]
    Singular,
    #[error("assembly or solution exceeded the numerical range")]
    NumericalRange,
    #[error("network assembly failed: {0}")]
    Assembly(CircuitError),
}

#[derive(Clone, Copy, Debug, Default)]
struct Junction {
    pressure: Option<f64>,
    injection: f64,
}

#[derive(Clone, Copy, Debug)]
struct Pipe {
    start: JunctionId,
    end: JunctionId,
    resistance: f64,
}

#[derive(Clone, Debug)]
struct Results {
    pressure: Vec<f64>,
    reservoir_flow: Vec<Option<f64>>,
    pipes: Vec<PipeResult>,
}

/// Editable network of linear hydraulic resistances and imposed boundaries.
#[derive(Clone, Debug, Default)]
pub struct PipeNetwork {
    junctions: Vec<Junction>,
    pipes: Vec<Pipe>,
    results: Option<Results>,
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
        for junction in [start, end] {
            if junction.0 >= self.junctions.len() {
                return Err(FluidError::UnknownJunction(junction));
            }
        }
        if start == end {
            return Err(FluidError::SameJunction);
        }
        validate_resistance(resistance)?;
        let id = PipeId(self.pipes.len());
        self.pipes.push(Pipe {
            start,
            end,
            resistance,
        });
        self.results = None;
        Ok(id)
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

    /// Solves junction continuity and the linear pressure-drop law for each pipe.
    pub fn evaluate(&mut self) -> Result<(), FluidError> {
        self.results = None;

        // Pressure and volumetric flow satisfy the same node balances as
        // voltage and current in a DC resistor network.
        let mut circuit = Circuit::new();
        let reference = circuit.ground();
        let nodes: Vec<_> = self.junctions.iter().map(|_| circuit.add_node()).collect();
        let mut reservoirs: Vec<Option<BranchId>> = Vec::with_capacity(nodes.len());
        for (&node, junction) in nodes.iter().zip(&self.junctions) {
            let reservoir = junction
                .pressure
                .map(|pressure| circuit.add_voltage_source(node, reference, pressure))
                .transpose()
                .map_err(FluidError::Assembly)?;
            reservoirs.push(reservoir);
            if junction.injection != 0.0 {
                circuit
                    .add_current_source(reference, node, junction.injection)
                    .map_err(FluidError::Assembly)?;
            }
        }
        let pipes = self
            .pipes
            .iter()
            .map(|pipe| {
                circuit
                    .add_resistor(nodes[pipe.start.0], nodes[pipe.end.0], pipe.resistance)
                    .map_err(FluidError::Assembly)
            })
            .collect::<Result<Vec<_>, _>>()?;
        circuit.evaluate().map_err(|error| match error {
            CircuitError::Singular => FluidError::Singular,
            CircuitError::NumericalRange => FluidError::NumericalRange,
            other => FluidError::Assembly(other),
        })?;

        self.results = Some(Results {
            pressure: nodes
                .into_iter()
                .map(|node| circuit.node_voltage(node).expect("solved junction node"))
                .collect(),
            reservoir_flow: reservoirs
                .into_iter()
                .map(|branch| {
                    branch.map(|branch| {
                        -circuit
                            .branch_result(branch)
                            .expect("solved pressure boundary")
                            .current
                    })
                })
                .collect(),
            pipes: pipes
                .into_iter()
                .map(|branch| {
                    let result = circuit.branch_result(branch).expect("solved pipe branch");
                    PipeResult {
                        pressure_drop: result.voltage,
                        flow: result.current,
                    }
                })
                .collect(),
        });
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
