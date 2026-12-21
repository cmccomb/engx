use nalgebra::{DMatrix, DVector};

use crate::{AcBranchResult, AcResults, Circuit, CircuitError, Component, NodeId, Phasor};

const ZERO: Phasor = Phasor::new(0.0, 0.0);

#[derive(Clone, Copy)]
enum Equation {
    Admittance(Phasor),
    Current(Phasor),
    Voltage(Phasor),
    ControlledCurrent([NodeId; 2], f64),
    ControlledVoltage([NodeId; 2], f64),
}

impl Equation {
    fn new(component: Component, omega: Option<f64>) -> Result<Self, CircuitError> {
        use Component::*;
        let dc = |value: f64| Phasor::from(if omega.is_none() { value } else { 0.0 });
        let equation = match component {
            Resistor(value) => Self::Admittance(Phasor::from(value.recip())),
            Capacitor(value) => match omega {
                None => Self::Admittance(ZERO),
                Some(omega) => Self::Admittance(Phasor::new(0.0, reactive_product(omega, value)?)),
            },
            Inductor(value) => match omega {
                None => Self::Voltage(ZERO),
                Some(omega) => {
                    let admittance = reactive_product(omega, value)?.recip();
                    if !admittance.is_finite() {
                        return Err(CircuitError::NumericalRange);
                    }
                    Self::Admittance(Phasor::new(0.0, -admittance))
                }
            },
            CurrentSource(value) => Self::Current(dc(value)),
            VoltageSource(value) => Self::Voltage(dc(value)),
            CurrentSignal { dc, ac } => Self::Current(omega.map_or_else(|| dc.into(), |_| ac)),
            VoltageSignal { dc, ac } => Self::Voltage(omega.map_or_else(|| dc.into(), |_| ac)),
            VoltageControlledCurrent {
                control_start,
                control_end,
                siemens,
            } => Self::ControlledCurrent([control_start, control_end], siemens),
            VoltageControlledVoltage {
                control_start,
                control_end,
                gain,
            } => Self::ControlledVoltage([control_start, control_end], gain),
        };
        Ok(equation)
    }

    fn voltage_constraint(&self) -> bool {
        matches!(self, Self::Voltage(_) | Self::ControlledVoltage(..))
    }
}

pub(super) fn solve(circuit: &Circuit, omega: Option<f64>) -> Result<AcResults, CircuitError> {
    let equations: Vec<_> = circuit
        .branches
        .iter()
        .map(|branch| Equation::new(branch.component, omega))
        .collect::<Result<_, _>>()?;
    let voltage_unknowns = circuit.node_count - 1;
    let extra = equations
        .iter()
        .filter(|equation| equation.voltage_constraint())
        .count();
    let size = voltage_unknowns + extra;
    let mut matrix = DMatrix::zeros(size, size);
    let mut rhs = DVector::zeros(size);
    let mut source_index = voltage_unknowns;
    for (branch, &equation) in circuit.branches.iter().zip(&equations) {
        let output = [branch.start, branch.end];
        match equation {
            Equation::Admittance(y) => cross_stamp(&mut matrix, output, output, y),
            Equation::Current(current) => {
                for (row, sign) in terminals(output) {
                    rhs[row] -= sign * current;
                }
            }
            Equation::ControlledCurrent(input, gain) => {
                cross_stamp(&mut matrix, output, input, gain.into())
            }
            Equation::Voltage(_) | Equation::ControlledVoltage(..) => {
                for (row, sign) in terminals(output) {
                    matrix[(row, source_index)] += sign;
                    matrix[(source_index, row)] += sign;
                }
                match equation {
                    Equation::Voltage(value) => rhs[source_index] = value,
                    Equation::ControlledVoltage(input, gain) => {
                        for (col, sign) in terminals(input) {
                            matrix[(source_index, col)] -= sign * gain;
                        }
                    }
                    _ => unreachable!(),
                }
                source_index += 1;
            }
        }
    }

    let solution = equilibrated_solve(matrix, rhs)?;
    let voltages: Vec<_> = std::iter::once(ZERO)
        .chain(solution.iter().take(voltage_unknowns).copied())
        .collect();
    let mut source_currents = solution.iter().skip(voltage_unknowns).copied();
    let mut branches = Vec::with_capacity(equations.len());
    for (branch, equation) in circuit.branches.iter().zip(equations) {
        let voltage = voltages[branch.start.0] - voltages[branch.end.0];
        let current = match equation {
            Equation::Admittance(y) => y * voltage,
            Equation::Current(current) => current,
            Equation::ControlledCurrent([start, end], gain) => {
                (voltages[start.0] - voltages[end.0]) * gain
            }
            Equation::Voltage(_) | Equation::ControlledVoltage(..) => source_currents
                .next()
                .expect("one unknown per voltage constraint"),
        };
        let power = voltage * current.conj();
        if [voltage, current, power]
            .into_iter()
            .any(|value| !finite(value))
        {
            return Err(CircuitError::NumericalRange);
        }
        branches.push(AcBranchResult {
            voltage,
            current,
            power,
        });
    }
    Ok(AcResults { voltages, branches })
}

fn terminals([start, end]: [NodeId; 2]) -> impl Iterator<Item = (usize, Phasor)> + Clone {
    [(start.0, 1.0), (end.0, -1.0)]
        .into_iter()
        .filter_map(|(node, sign)| node.checked_sub(1).map(|index| (index, sign.into())))
}

fn cross_stamp(
    matrix: &mut DMatrix<Phasor>,
    output: [NodeId; 2],
    input: [NodeId; 2],
    gain: Phasor,
) {
    if input[0] == input[1] {
        return;
    }
    for (row, row_sign) in terminals(output) {
        for (column, column_sign) in terminals(input) {
            matrix[(row, column)] += row_sign * column_sign * gain;
        }
    }
}

fn finite(value: Phasor) -> bool {
    value.re.is_finite() && value.im.is_finite()
}

fn equilibrated_solve(
    mut matrix: DMatrix<Phasor>,
    mut rhs: DVector<Phasor>,
) -> Result<DVector<Phasor>, CircuitError> {
    if rhs.is_empty() {
        return Ok(rhs);
    }
    if matrix.iter().chain(rhs.iter()).any(|&value| !finite(value)) {
        return Err(CircuitError::NumericalRange);
    }
    // Kirchhoff current rows and voltage constraints use different units.
    for (index, mut row) in matrix.row_iter_mut().enumerate() {
        let scale = row
            .iter()
            .map(|v| magnitude_scale(*v))
            .fold(0.0_f64, f64::max);
        if scale == 0.0 {
            return Err(CircuitError::Singular);
        }
        row.apply(|value| *value /= scale);
        rhs[index] /= scale;
    }
    let mut column_scales = Vec::with_capacity(rhs.len());
    for mut column in matrix.column_iter_mut() {
        let scale = column
            .iter()
            .map(|v| magnitude_scale(*v))
            .fold(0.0_f64, f64::max);
        if scale == 0.0 {
            return Err(CircuitError::Singular);
        }
        column.apply(|value| *value /= scale);
        column_scales.push(scale);
    }
    if rhs.iter().any(|&value| !finite(value)) {
        return Err(CircuitError::NumericalRange);
    }
    let factor = matrix.full_piv_lu();
    let pivots = factor.u().diagonal();
    let scale = pivots
        .iter()
        .map(|p| magnitude_scale(*p))
        .fold(0.0_f64, f64::max);
    let tolerance = 1e-12_f64.max(f64::EPSILON * rhs.len() as f64) * scale;
    if pivots
        .iter()
        .any(|&pivot| magnitude_scale(pivot) <= tolerance)
    {
        return Err(CircuitError::Singular);
    }
    let mut solution = factor.solve(&rhs).ok_or(CircuitError::Singular)?;
    for (value, scale) in solution.iter_mut().zip(column_scales) {
        *value /= scale;
        if !finite(*value) {
            return Err(CircuitError::NumericalRange);
        }
    }
    Ok(solution)
}

fn magnitude_scale(value: Phasor) -> f64 {
    value.re.abs().max(value.im.abs())
}

fn reactive_product(omega: f64, value: f64) -> Result<f64, CircuitError> {
    let product = omega * value;
    if product.is_finite() && product > 0.0 {
        Ok(product)
    } else {
        Err(CircuitError::NumericalRange)
    }
}
