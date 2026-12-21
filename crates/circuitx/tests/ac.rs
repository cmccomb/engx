use circuitx::{Circuit, CircuitError, Component, Phasor};
use std::f64::consts::TAU;

fn near(actual: Phasor, expected: Phasor) {
    assert!(
        (actual - expected).norm() < 1e-10,
        "expected {expected}, got {actual}"
    );
}

#[test]
fn rlc_network_recovers_resonance_and_complex_power() -> Result<(), CircuitError> {
    let mut circuit = Circuit::new();
    let g = circuit.ground();
    let supply = circuit.add_node();
    let r_node = circuit.add_node();
    let l_node = circuit.add_node();
    let source = circuit.add_branch(
        supply,
        g,
        Component::VoltageSignal {
            ac: Phasor::new(3.0, 4.0),
            dc: 0.0,
        },
    )?;
    let resistor = circuit.add_resistor(supply, r_node, 2.0)?;
    let inductor = circuit.add_branch(r_node, l_node, Component::Inductor(1.0))?;
    let capacitor = circuit.add_branch(l_node, g, Component::Capacitor(0.25))?;
    let resonance = circuit.evaluate_ac(2.0 / TAU)?;
    let expected = Phasor::new(1.5, 2.0);
    for branch in [resistor, inductor, capacitor] {
        near(resonance.branch_result(branch).unwrap().current, expected);
    }
    let total_power = [source, resistor, inductor, capacitor]
        .into_iter()
        .map(|id| resonance.branch_result(id).unwrap().power)
        .sum();
    near(total_power, 0.0.into());
    let off_resonance = circuit.evaluate_ac(1.0 / TAU)?;
    near(
        off_resonance.branch_result(resistor).unwrap().current,
        Phasor::new(3.0, 4.0) / Phasor::new(2.0, -3.0),
    );
    circuit.evaluate()?;
    assert_eq!(circuit.branch_result(capacitor).unwrap().current, 0.0);
    Ok(())
}

#[test]
fn dependent_sources_work_in_dc_and_ac() -> Result<(), CircuitError> {
    let mut circuit = Circuit::new();
    let g = circuit.ground();
    let input = circuit.add_node();
    let buffered = circuit.add_node();
    let output = circuit.add_node();
    circuit.add_branch(
        input,
        g,
        Component::VoltageSignal {
            dc: 1.0,
            ac: Phasor::new(0.0, 1.0),
        },
    )?;
    circuit.add_branch(
        buffered,
        g,
        Component::VoltageControlledVoltage {
            control_start: input,
            control_end: g,
            gain: 5.0,
        },
    )?;
    circuit.add_branch(
        g,
        output,
        Component::VoltageControlledCurrent {
            control_start: buffered,
            control_end: g,
            siemens: 0.1,
        },
    )?;
    circuit.add_resistor(output, g, 10.0)?;
    circuit.evaluate()?;
    near(circuit.node_voltage(output).unwrap().into(), 5.0.into());
    let ac = circuit.evaluate_ac(60.0)?;
    near(ac.node_voltage(output).unwrap(), Phasor::new(0.0, 5.0));
    near(circuit.node_voltage(output).unwrap().into(), 5.0.into());
    assert!(matches!(
        circuit.evaluate_ac(0.0),
        Err(CircuitError::InvalidFrequency)
    ));
    Ok(())
}
