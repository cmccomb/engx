use circuitx::{Circuit, CircuitError};

use crate::{FluidError, Pipe, PipeNetwork, PipeResult, Results};

pub(super) fn solve(network: &PipeNetwork) -> Result<Results, FluidError> {
    let n = network.junctions.len();
    let elevation: Vec<_> = network
        .junctions
        .iter()
        .map(|j| network.density * network.gravity * j.elevation)
        .collect();
    let absolute_fixed: Vec<_> = network
        .junctions
        .iter()
        .zip(&elevation)
        .map(|(j, &elevation)| j.pressure.map(|pressure| pressure + elevation))
        .collect();
    if elevation
        .iter()
        .chain(absolute_fixed.iter().flatten())
        .any(|value| !value.is_finite())
    {
        return Err(FluidError::NumericalRange);
    }
    // Use one potential datum per connected component, so Newton updates
    // do not lose precision against a large common absolute pressure.
    let datum = connected_datums(network, &absolute_fixed)?;
    let fixed: Vec<_> = absolute_fixed
        .iter()
        .zip(&datum)
        .map(|(value, &datum)| value.map(|value| value - datum))
        .collect();
    let mut potential: Vec<_> = fixed.iter().map(|value| value.unwrap_or(0.0)).collect();
    for _ in 0..100 {
        let state = state(network, &potential, &fixed)?;
        if state.max_unbalanced_residual == 0.0 {
            let pressure: Vec<_> = (0..n)
                .map(|i| {
                    network.junctions[i]
                        .pressure
                        .unwrap_or(potential[i] + (datum[i] - elevation[i]))
                })
                .collect();
            let pipes: Vec<_> = network
                .pipes
                .iter()
                .zip(state.flows)
                .map(|(pipe, flow)| {
                    let (a, b) = (pipe.start.0, pipe.end.0);
                    PipeResult {
                        pressure_drop: (potential[a] - potential[b])
                            - (elevation[a] - elevation[b]),
                        flow,
                    }
                })
                .collect();
            if pressure
                .iter()
                .chain(pipes.iter().map(|p| &p.pressure_drop))
                .any(|value| !value.is_finite())
            {
                return Err(FluidError::NumericalRange);
            }
            return Ok(Results {
                pressure,
                reservoir_flow: (0..n)
                    .map(|i| fixed[i].map(|_| state.residual[i]))
                    .collect(),
                pipes,
            });
        }

        let correction = pressure_step(network, &state, &fixed)?;
        // Backtrack across reversals or near-zero quadratic pressure drops.
        let mut accepted = false;
        let mut step = 1.0;
        for _ in 0..30 {
            let candidate: Vec<_> = potential
                .iter()
                .zip(&correction)
                .map(|(&value, &change)| value + step * change)
                .collect();
            match self::state(network, &candidate, &fixed) {
                Ok(next) if next.max_unbalanced_residual < state.max_unbalanced_residual => {
                    potential = candidate;
                    accepted = true;
                    break;
                }
                Ok(_) | Err(FluidError::NumericalRange) => {}
                Err(error) => return Err(error),
            }
            step *= 0.5;
        }
        if !accepted {
            return Err(FluidError::NoConvergence);
        }
    }
    Err(FluidError::NoConvergence)
}

fn connected_datums(network: &PipeNetwork, fixed: &[Option<f64>]) -> Result<Vec<f64>, FluidError> {
    let mut adjacent = vec![Vec::new(); fixed.len()];
    for pipe in &network.pipes {
        adjacent[pipe.start.0].push(pipe.end.0);
        adjacent[pipe.end.0].push(pipe.start.0);
    }
    let mut datums = vec![None; fixed.len()];
    for (anchor, &datum) in fixed.iter().enumerate() {
        if datum.is_none() || datums[anchor].is_some() {
            continue;
        }
        datums[anchor] = datum;
        let mut open = vec![anchor];
        while let Some(i) = open.pop() {
            for &neighbor in &adjacent[i] {
                if datums[neighbor].is_none() {
                    datums[neighbor] = datum;
                    open.push(neighbor);
                }
            }
        }
    }
    datums
        .into_iter()
        .map(|value| value.ok_or(FluidError::Singular))
        .collect()
}

struct State {
    flows: Vec<f64>,
    slopes: Vec<f64>,
    residual: Vec<f64>,
    max_unbalanced_residual: f64,
}

fn state(
    network: &PipeNetwork,
    potential: &[f64],
    fixed: &[Option<f64>],
) -> Result<State, FluidError> {
    let mut residual: Vec<_> = network
        .junctions
        .iter()
        .map(|junction| -junction.injection)
        .collect();
    let mut flow_scales: Vec<_> = residual.iter().map(|value| value.abs()).collect();
    let mut within_pressure_roundoff: Vec<_> = residual.iter().map(|&value| value == 0.0).collect();
    let mut flows = Vec::with_capacity(network.pipes.len());
    let mut slopes = Vec::with_capacity(network.pipes.len());
    for pipe in &network.pipes {
        let (start, end) = (pipe.start.0, pipe.end.0);
        let driving = potential[start] - potential[end] + pipe.pressure_rise;
        // An unforced junction can be effectively static if every incident
        // driving drop is within the precision of its pressure terms.
        let pressure_scale = potential[start]
            .abs()
            .max(potential[end].abs())
            .max(pipe.pressure_rise.abs());
        if driving.abs() > f64::EPSILON * pressure_scale {
            within_pressure_roundoff[start] = false;
            within_pressure_roundoff[end] = false;
        }
        let flow = flow_for_drop(pipe, driving);
        // A positive tangent floor on purely quadratic links gives a finite
        // Newton step at zero flow. The residual still uses the exact law.
        let tangent_flow = if pipe.loss.linear == 0.0 && driving.abs() < 1e-8 {
            flow_for_drop(pipe, 1e-8)
        } else {
            flow.abs()
        };
        let slope = pipe.loss.linear + 2.0 * (pipe.loss.quadratic * tangent_flow);
        if !flow.is_finite() || !slope.is_finite() || slope <= 0.0 {
            return Err(FluidError::NumericalRange);
        }
        residual[start] += flow;
        residual[end] -= flow;
        flow_scales[start] = flow_scales[start].max(flow.abs());
        flow_scales[end] = flow_scales[end].max(flow.abs());
        flows.push(flow);
        slopes.push(slope);
    }
    if residual.iter().any(|value| !value.is_finite()) {
        return Err(FluidError::NumericalRange);
    }
    // Use junction-local flow scales for continuity. Once a residual meets
    // its tolerance, it should not obscure progress at another junction.
    let max_unbalanced_residual = (0..residual.len())
        .filter(|&junction| fixed[junction].is_none() && !within_pressure_roundoff[junction])
        .filter_map(|junction| {
            let magnitude = residual[junction].abs();
            (magnitude > 1e-10 * flow_scales[junction]).then_some(magnitude)
        })
        .fold(0.0_f64, f64::max);
    Ok(State {
        flows,
        slopes,
        residual,
        max_unbalanced_residual,
    })
}

fn flow_for_drop(pipe: &Pipe, driving: f64) -> f64 {
    let loss = pipe.loss;
    if loss.quadratic == 0.0 {
        return driving / loss.linear;
    }
    if driving == 0.0 {
        return 0.0;
    }
    let root = loss.quadratic.sqrt() * driving.abs().sqrt();
    let half = 0.5 * loss.linear;
    driving / (half + half.hypot(root))
}

fn pressure_step(
    network: &PipeNetwork,
    state: &State,
    fixed: &[Option<f64>],
) -> Result<Vec<f64>, FluidError> {
    // Solve the Newton linearization with the same KCL equations as a
    // resistive circuit. A boundary's pressure correction is zero.
    let mut circuit = Circuit::new();
    let ground = circuit.ground();
    let nodes: Vec<_> = fixed
        .iter()
        .map(|value| {
            if value.is_some() {
                ground
            } else {
                circuit.add_node()
            }
        })
        .collect();
    for (pipe, &slope) in network.pipes.iter().zip(&state.slopes) {
        let (start, end) = (nodes[pipe.start.0], nodes[pipe.end.0]);
        if start != end {
            circuit
                .add_resistor(start, end, slope)
                .map_err(FluidError::Assembly)?;
        }
    }
    for (&node, &residual) in nodes.iter().zip(&state.residual) {
        if node != ground {
            circuit
                .add_current_source(node, ground, residual)
                .map_err(FluidError::Assembly)?;
        }
    }
    circuit.evaluate().map_err(|error| match error {
        CircuitError::Singular => FluidError::Singular,
        CircuitError::NumericalRange => FluidError::NumericalRange,
        other => FluidError::Assembly(other),
    })?;
    Ok(nodes
        .into_iter()
        .map(|node| {
            circuit
                .node_voltage(node)
                .expect("solved pressure correction")
        })
        .collect())
}
