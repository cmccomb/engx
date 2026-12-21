#![doc = include_str!("../README.md")]

mod analysis;

use thiserror::Error;

/// Complex RMS phasor, stored as real and imaginary parts.
pub type Phasor = nalgebra::Complex<f64>;

/// Identifies a node in its parent circuit.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash)]
pub struct NodeId(usize);

/// Identifies an oriented branch in its parent circuit.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash)]
pub struct BranchId(usize);

/// A linear branch between two nodes.
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum Component {
    /// Positive resistance in ohms.
    Resistor(f64),
    /// Imposed current in amperes, positive from start to end.
    CurrentSource(f64),
    /// Imposed voltage in volts, start potential minus end potential.
    VoltageSource(f64),
    /// Capacitance in farads.
    Capacitor(f64),
    /// Inductance in henries.
    Inductor(f64),
    /// Independent current source with separate DC and AC operating values.
    CurrentSignal { dc: f64, ac: Phasor },
    /// Independent voltage source with separate DC and AC operating values.
    VoltageSignal { dc: f64, ac: Phasor },
    /// Output current in A is `siemens * (V(control_start) - V(control_end))`.
    VoltageControlledCurrent {
        control_start: NodeId,
        control_end: NodeId,
        siemens: f64,
    },
    /// Output voltage in V is `gain * (V(control_start) - V(control_end))`.
    VoltageControlledVoltage {
        control_start: NodeId,
        control_end: NodeId,
        gain: f64,
    },
}

/// Voltage, current, and absorbed power of an oriented branch.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct BranchResult {
    /// Voltage difference in V, start minus end.
    pub voltage: f64,
    /// Current in A, positive from start to end.
    pub current: f64,
    /// Absorbed power in W. A delivering source has negative absorbed power.
    pub power: f64,
}

/// Phasor branch voltage and current and absorbed complex power in VA.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct AcBranchResult {
    pub voltage: Phasor,
    pub current: Phasor,
    pub power: Phasor,
}

/// Immutable solution at one frequency.
#[derive(Clone, Debug)]
pub struct AcResults {
    voltages: Vec<Phasor>,
    branches: Vec<AcBranchResult>,
}

impl AcResults {
    pub fn node_voltage(&self, node: NodeId) -> Option<Phasor> {
        self.voltages.get(node.0).copied()
    }

    pub fn branch_result(&self, branch: BranchId) -> Option<AcBranchResult> {
        self.branches.get(branch.0).copied()
    }
}

#[derive(Clone, Debug, Error, PartialEq, Eq)]
pub enum CircuitError {
    #[error("unknown node {0:?}")]
    UnknownNode(NodeId),
    #[error("unknown branch {0:?}")]
    UnknownBranch(BranchId),
    #[error("branch endpoints must be distinct")]
    SameNode,
    #[error("resistance and conductance must be positive and finite")]
    InvalidResistance,
    #[error("capacitance and inductance must be positive and finite")]
    InvalidReactiveValue,
    #[error("AC frequency in hertz must be positive and finite")]
    InvalidFrequency,
    #[error("source value must be finite")]
    InvalidSource,
    #[error("the circuit is singular or ill-conditioned; check floating nodes and ideal voltage constraints")]
    Singular,
    #[error("assembly or solution exceeded the numerical range")]
    NumericalRange,
}

#[derive(Clone, Copy, Debug)]
struct Branch {
    start: NodeId,
    end: NodeId,
    component: Component,
}

#[derive(Clone, Debug)]
struct Results {
    voltages: Vec<f64>,
    branches: Vec<BranchResult>,
}

/// Editable circuit with a ground node and results from its last successful solve.
#[derive(Clone, Debug)]
pub struct Circuit {
    node_count: usize,
    branches: Vec<Branch>,
    results: Option<Results>,
}

impl Default for Circuit {
    fn default() -> Self {
        Self::new()
    }
}

impl Circuit {
    pub fn new() -> Self {
        Self {
            node_count: 1,
            branches: Vec::new(),
            results: None,
        }
    }

    /// The reference node at zero volts.
    pub const fn ground(&self) -> NodeId {
        NodeId(0)
    }

    pub fn add_node(&mut self) -> NodeId {
        let id = NodeId(self.node_count);
        self.node_count += 1;
        self.results = None;
        id
    }

    pub fn node_count(&self) -> usize {
        self.node_count
    }

    pub fn branch_count(&self) -> usize {
        self.branches.len()
    }

    pub fn add_resistor(
        &mut self,
        start: NodeId,
        end: NodeId,
        ohms: f64,
    ) -> Result<BranchId, CircuitError> {
        self.add_branch(start, end, Component::Resistor(ohms))
    }

    pub fn add_current_source(
        &mut self,
        start: NodeId,
        end: NodeId,
        amps: f64,
    ) -> Result<BranchId, CircuitError> {
        self.add_branch(start, end, Component::CurrentSource(amps))
    }

    pub fn add_voltage_source(
        &mut self,
        start: NodeId,
        end: NodeId,
        volts: f64,
    ) -> Result<BranchId, CircuitError> {
        self.add_branch(start, end, Component::VoltageSource(volts))
    }

    pub fn add_branch(
        &mut self,
        start: NodeId,
        end: NodeId,
        component: Component,
    ) -> Result<BranchId, CircuitError> {
        for node in [start, end] {
            if node.0 >= self.node_count {
                return Err(CircuitError::UnknownNode(node));
            }
        }
        if start == end {
            return Err(CircuitError::SameNode);
        }
        self.validate(component)?;
        let id = BranchId(self.branches.len());
        self.branches.push(Branch {
            start,
            end,
            component,
        });
        self.results = None;
        Ok(id)
    }

    /// Replaces a branch's component and invalidates results after a successful edit.
    pub fn set_component(
        &mut self,
        branch: BranchId,
        component: Component,
    ) -> Result<(), CircuitError> {
        self.validate(component)?;
        self.branches
            .get_mut(branch.0)
            .ok_or(CircuitError::UnknownBranch(branch))?
            .component = component;
        self.results = None;
        Ok(())
    }

    /// Solves for node voltages and branch results using modified nodal analysis.
    pub fn evaluate(&mut self) -> Result<(), CircuitError> {
        self.results = None;
        let solution = analysis::solve(self, None)?;
        self.results = Some(Results {
            voltages: solution.voltages.into_iter().map(|v| v.re).collect(),
            branches: solution
                .branches
                .into_iter()
                .map(|b| BranchResult {
                    voltage: b.voltage.re,
                    current: b.current.re,
                    power: b.power.re,
                })
                .collect(),
        });
        Ok(())
    }

    /// Solves linear sinusoidal steady state at the specified frequency in Hz.
    ///
    /// An ideal DC source has zero AC excitation. Use a signal component to
    /// set an AC excitation. This leaves any cached DC results available.
    pub fn evaluate_ac(&self, frequency_hz: f64) -> Result<AcResults, CircuitError> {
        let omega = std::f64::consts::TAU * frequency_hz;
        if !omega.is_finite() || omega <= 0.0 {
            return Err(CircuitError::InvalidFrequency);
        }
        analysis::solve(self, Some(omega))
    }

    pub fn node_voltage(&self, node: NodeId) -> Option<f64> {
        self.results.as_ref()?.voltages.get(node.0).copied()
    }

    pub fn branch_result(&self, branch: BranchId) -> Option<BranchResult> {
        self.results.as_ref()?.branches.get(branch.0).copied()
    }

    fn validate(&self, component: Component) -> Result<(), CircuitError> {
        match component {
            Component::Resistor(value)
                if value <= 0.0 || !value.is_finite() || !value.recip().is_finite() =>
            {
                Err(CircuitError::InvalidResistance)
            }
            Component::Capacitor(value) | Component::Inductor(value)
                if value <= 0.0 || !value.is_finite() =>
            {
                Err(CircuitError::InvalidReactiveValue)
            }
            Component::CurrentSource(value) | Component::VoltageSource(value)
                if !value.is_finite() =>
            {
                Err(CircuitError::InvalidSource)
            }
            Component::CurrentSignal { dc, ac } | Component::VoltageSignal { dc, ac }
                if !dc.is_finite() || !ac.re.is_finite() || !ac.im.is_finite() =>
            {
                Err(CircuitError::InvalidSource)
            }
            Component::VoltageControlledCurrent {
                control_start,
                control_end,
                siemens: gain,
            }
            | Component::VoltageControlledVoltage {
                control_start,
                control_end,
                gain,
            } => {
                for node in [control_start, control_end] {
                    if node.0 >= self.node_count {
                        return Err(CircuitError::UnknownNode(node));
                    }
                }
                if !gain.is_finite() {
                    return Err(CircuitError::InvalidSource);
                }
                Ok(())
            }
            _ => Ok(()),
        }
    }
}
