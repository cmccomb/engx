use fluidx::{laminar_pipe_resistance, FluidError, PipeNetwork};

fn near(actual: f64, expected: f64) {
    assert!(
        (actual - expected).abs() < 1e-10 * expected.abs().max(1.0),
        "expected {expected}, got {actual}"
    );
}

#[test]
fn series_pipes_with_withdrawal_conserve_flow() -> Result<(), FluidError> {
    let mut network = PipeNetwork::new();
    let inlet = network.add_junction();
    let tee = network.add_junction();
    let outlet = network.add_junction();
    network.set_pressure(inlet, Some(120.0))?;
    network.set_pressure(outlet, Some(0.0))?;
    network.set_injection(tee, -1e-5)?;
    let upstream = network.add_pipe(inlet, tee, 4e6)?;
    let downstream = network.add_pipe(outlet, tee, 2e6)?;
    network.evaluate()?;
    let incoming = network.pipe_result(upstream).unwrap().flow;
    let outgoing = -network.pipe_result(downstream).unwrap().flow;
    near(network.junction_pressure(tee).unwrap(), 80.0 / 3.0);
    near(incoming - outgoing, 1e-5);
    near(network.reservoir_flow(inlet).unwrap(), incoming);
    near(network.reservoir_flow(outlet).unwrap(), -outgoing);
    assert_eq!(network.reservoir_flow(tee), None);

    network.set_pressure(inlet, None)?;
    assert_eq!(network.pipe_result(upstream), None);
    network.set_pressure(outlet, None)?;
    assert_eq!(network.evaluate(), Err(FluidError::Singular));
    Ok(())
}

#[test]
fn laminar_flow_obeys_diameter_to_the_fourth_scaling() -> Result<(), FluidError> {
    let a = laminar_pipe_resistance(0.001, 2.0, 0.01)?;
    let b = laminar_pipe_resistance(0.001, 2.0, 0.02)?;
    near(a / b, 16.0);
    Ok(())
}
