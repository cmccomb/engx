use circuitx::{Circuit, CircuitError, Component};

fn near(actual: f64, expected: f64) {
    assert!(
        (actual - expected).abs() < 1e-10,
        "expected {expected}, got {actual}"
    );
}

#[test]
fn floating_voltage_source_between_nodes_forms_a_supernode() -> Result<(), CircuitError> {
    let mut circuit = Circuit::new();
    let ground = circuit.ground();
    let high = circuit.add_node();
    let low = circuit.add_node();
    let source = circuit.add_voltage_source(high, low, 6.0)?;
    let high_resistor = circuit.add_resistor(high, ground, 2.0)?;
    let low_resistor = circuit.add_resistor(low, ground, 4.0)?;
    circuit.evaluate()?;

    near(circuit.node_voltage(high).unwrap(), 2.0);
    near(circuit.node_voltage(low).unwrap(), -4.0);
    near(circuit.branch_result(source).unwrap().current, -1.0);
    let net_power = [source, high_resistor, low_resistor]
        .iter()
        .map(|&branch| circuit.branch_result(branch).unwrap().power)
        .sum();
    near(net_power, 0.0);
    Ok(())
}

#[test]
fn current_source_drives_parallel_resistors_and_edits_invalidate() -> Result<(), CircuitError> {
    let mut circuit = Circuit::new();
    let ground = circuit.ground();
    let output = circuit.add_node();
    let source = circuit.add_current_source(ground, output, 3.0)?;
    let a = circuit.add_resistor(output, ground, 4.0)?;
    let b = circuit.add_resistor(output, ground, 2.0)?;
    circuit.evaluate()?;
    near(circuit.node_voltage(output).unwrap(), 4.0);
    near(circuit.branch_result(a).unwrap().current, 1.0);
    near(circuit.branch_result(b).unwrap().current, 2.0);
    assert_eq!(
        circuit.set_component(a, Component::Resistor(0.0)),
        Err(CircuitError::InvalidResistance)
    );
    near(circuit.node_voltage(output).unwrap(), 4.0);
    circuit.set_component(source, Component::CurrentSource(1.5))?;
    assert_eq!(circuit.node_voltage(output), None);
    circuit.evaluate()?;
    near(circuit.node_voltage(output).unwrap(), 2.0);
    Ok(())
}

#[test]
fn floating_and_redundant_ideal_source_networks_are_singular() -> Result<(), CircuitError> {
    let mut circuit = Circuit::new();
    let ground = circuit.ground();
    let a = circuit.add_node();
    let b = circuit.add_node();
    circuit.add_resistor(a, b, 10.0)?;
    assert_eq!(circuit.evaluate(), Err(CircuitError::Singular));
    circuit.add_voltage_source(a, ground, 1.0)?;
    circuit.evaluate()?;
    circuit.add_voltage_source(a, ground, 1.0)?;
    assert_eq!(circuit.evaluate(), Err(CircuitError::Singular));
    assert_eq!(circuit.node_voltage(a), None);
    Ok(())
}
