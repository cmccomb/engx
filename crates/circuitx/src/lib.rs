#![doc = include_str!("../README.md")]

mod analysis;

use thiserror::Error;

/// Identifies a node in its parent circuit.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash)]
pub struct NodeId(usize);

/// Identifies an oriented branch in its parent circuit.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash)]
pub struct BranchId(usize);

/// A linear DC branch between two nodes.
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum Component {
    /// Positive resistance in ohms.
    Resistor(f64),
    /// Imposed current in amperes, positive from start to end.
    CurrentSource(f64),
    /// Imposed voltage in volts, start potential minus end potential.
    VoltageSource(f64),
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
        validate(component)?;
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
        validate(component)?;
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
        self.results = Some(analysis::solve(self)?);
        Ok(())
    }

    pub fn node_voltage(&self, node: NodeId) -> Option<f64> {
        self.results.as_ref()?.voltages.get(node.0).copied()
    }

    pub fn branch_result(&self, branch: BranchId) -> Option<BranchResult> {
        self.results.as_ref()?.branches.get(branch.0).copied()
    }
}

fn validate(component: Component) -> Result<(), CircuitError> {
    match component {
        Component::Resistor(value)
            if value <= 0.0 || !value.is_finite() || !value.recip().is_finite() =>
        {
            Err(CircuitError::InvalidResistance)
        }
        Component::CurrentSource(value) | Component::VoltageSource(value) if !value.is_finite() => {
            Err(CircuitError::InvalidSource)
        }
        _ => Ok(()),
    }
}
