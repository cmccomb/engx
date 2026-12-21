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

#[test]
fn loop_balances_pump_head_elevation_and_mixed_losses() -> Result<(), FluidError> {
    use fluidx::PipeLoss;
    let mut network = PipeNetwork::new();
    network.set_hydrostatics(1_000.0, 10.0)?;
    let inlet = network.add_junction();
    let tee = network.add_junction();
    let outlet = network.add_junction();
    network.set_pressure(inlet, Some(0.0))?;
    network.set_pressure(outlet, Some(0.0))?;
    network.set_elevation(tee, 4.0)?;
    network.set_elevation(outlet, 10.0)?;
    let feed = network.add_pipe(inlet, tee, 1e8)?;
    network.set_pressure_rise(feed, 120_000.0)?;
    let linear = network.add_pipe(tee, outlet, 2.5e8)?;
    let reverse = network.add_loss_pipe(
        outlet,
        tee,
        PipeLoss {
            linear: 0.0,
            quadratic: 10_000.0 / (6e-5_f64).powi(2),
        },
    )?;
    network.evaluate()?;
    near(network.junction_pressure(tee).unwrap(), 70_000.0);
    near(network.pipe_result(feed).unwrap().flow, 1e-4);
    near(network.pipe_result(linear).unwrap().flow, 4e-5);
    near(network.pipe_result(reverse).unwrap().flow, -6e-5);
    near(network.reservoir_flow(outlet).unwrap(), -1e-4);
    Ok(())
}

#[test]
fn darcy_loss_matches_velocity_head_and_supports_zero_flow() -> Result<(), FluidError> {
    let mut network = PipeNetwork::new();
    let inlet = network.add_junction();
    let outlet = network.add_junction();
    let diameter = 0.05;
    let loss = fluidx::darcy_pipe_loss(1_000.0, 10.0, diameter, 0.025, 2.0)?;
    let pipe = network.add_loss_pipe(inlet, outlet, loss)?;
    network.set_pressure(inlet, Some(20_000.0))?;
    network.set_pressure(outlet, Some(20_000.0))?;
    network.evaluate()?;
    near(network.pipe_result(pipe).unwrap().flow, 0.0);
    network.set_pressure(outlet, Some(16_500.0))?;
    network.evaluate()?;
    near(
        network.pipe_result(pipe).unwrap().flow,
        std::f64::consts::PI * diameter * diameter / 4.0,
    );
    Ok(())
}

#[test]
fn small_pressure_drop_is_resolved_on_a_large_common_datum() -> Result<(), FluidError> {
    let mut network = PipeNetwork::new();
    let boundary = network.add_junction();
    let free = network.add_junction();
    let pipe = network.add_pipe(boundary, free, 5.0)?;
    network.set_pressure(boundary, Some(1e12))?;
    network.set_injection(free, -1e-7)?;
    network.evaluate()?;
    let result = network.pipe_result(pipe).unwrap();
    near(result.flow, 1e-7);
    near(result.pressure_drop, 5e-7);
    Ok(())
}
