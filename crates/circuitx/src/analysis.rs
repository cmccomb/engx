use nalgebra::{DMatrix, DVector};

use crate::{BranchResult, Circuit, CircuitError, Component, Results};

pub(super) fn solve(circuit: &Circuit) -> Result<Results, CircuitError> {
    let voltage_unknowns = circuit.node_count - 1;
    let source_count = circuit
        .branches
        .iter()
        .filter(|branch| matches!(branch.component, Component::VoltageSource(_)))
        .count();
    let size = voltage_unknowns + source_count;
    let mut matrix = DMatrix::zeros(size, size);
    let mut rhs = DVector::zeros(size);
    let mut source_index = voltage_unknowns;
    for branch in &circuit.branches {
        let endpoints = [(branch.start.0, 1.0), (branch.end.0, -1.0)];
        let terminals = endpoints
            .into_iter()
            .filter_map(|(node, sign)| node.checked_sub(1).map(|index| (index, sign)));
        match branch.component {
            Component::Resistor(resistance) => {
                for (row, row_sign) in terminals.clone() {
                    for (column, column_sign) in terminals.clone() {
                        matrix[(row, column)] += row_sign * column_sign / resistance;
                    }
                }
            }
            Component::CurrentSource(current) => {
                for (row, sign) in terminals {
                    rhs[row] -= sign * current;
                }
            }
            Component::VoltageSource(voltage) => {
                for (row, sign) in terminals {
                    matrix[(row, source_index)] = sign;
                    matrix[(source_index, row)] = sign;
                }
                rhs[source_index] = voltage;
                source_index += 1;
            }
        }
    }

    let solution = equilibrated_solve(matrix, rhs)?;
    let mut voltages = Vec::with_capacity(circuit.node_count);
    voltages.push(0.0);
    voltages.extend(solution.iter().take(voltage_unknowns).copied());
    let mut source_currents = solution.iter().skip(voltage_unknowns).copied();
    let mut branches = Vec::with_capacity(circuit.branches.len());
    for branch in &circuit.branches {
        let voltage = voltages[branch.start.0] - voltages[branch.end.0];
        let current = match branch.component {
            Component::Resistor(resistance) => voltage / resistance,
            Component::CurrentSource(current) => current,
            Component::VoltageSource(_) => source_currents
                .next()
                .expect("one unknown per voltage source"),
        };
        let power = voltage * current;
        if [voltage, current, power]
            .iter()
            .any(|value| !value.is_finite())
        {
            return Err(CircuitError::NumericalRange);
        }
        branches.push(BranchResult {
            voltage,
            current,
            power,
        });
    }
    Ok(Results { voltages, branches })
}

fn equilibrated_solve(
    mut matrix: DMatrix<f64>,
    mut rhs: DVector<f64>,
) -> Result<DVector<f64>, CircuitError> {
    if rhs.is_empty() {
        return Ok(rhs);
    }
    if matrix
        .iter()
        .chain(rhs.iter())
        .any(|value| !value.is_finite())
    {
        return Err(CircuitError::NumericalRange);
    }
    // Equilibrate Kirchhoff current rows and voltage constraints before the
    // rank check, since they use different units and may have different scales.
    for (index, mut row) in matrix.row_iter_mut().enumerate() {
        let scale = row.amax();
        if scale == 0.0 {
            return Err(CircuitError::Singular);
        }
        row /= scale;
        rhs[index] /= scale;
    }
    let mut column_scales = Vec::with_capacity(rhs.len());
    for mut column in matrix.column_iter_mut() {
        let scale = column.amax();
        if scale == 0.0 {
            return Err(CircuitError::Singular);
        }
        column /= scale;
        column_scales.push(scale);
    }
    if rhs.iter().any(|value| !value.is_finite()) {
        return Err(CircuitError::NumericalRange);
    }
    let factor = matrix.full_piv_lu();
    let pivots = factor.u().diagonal();
    let tolerance = 1e-12_f64.max(f64::EPSILON * rhs.len() as f64) * pivots.amax();
    if pivots.iter().any(|pivot| pivot.abs() <= tolerance) {
        return Err(CircuitError::Singular);
    }
    let mut solution = factor.solve(&rhs).ok_or(CircuitError::Singular)?;
    for (value, scale) in solution.iter_mut().zip(column_scales) {
        *value /= scale;
        if !value.is_finite() {
            return Err(CircuitError::NumericalRange);
        }
    }
    Ok(solution)
}
