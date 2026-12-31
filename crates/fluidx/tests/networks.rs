use fluidx::{laminar_pipe_resistance, FluidError, PipeLoss, PipeNetwork};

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

#[test]
fn low_flow_is_balanced_alongside_a_high_flow_branch() -> Result<(), FluidError> {
    let resistance = 1e9;
    for injection in [1e-9, -1e-12, 1e-18] {
        for shared_outlet in [false, true] {
            let mut network = PipeNetwork::new();
            let inlet = network.add_junction();
            let outlet = network.add_junction();
            let low_flow = network.add_pipe(inlet, outlet, resistance)?;
            network.set_pressure(outlet, Some(0.0))?;
            network.set_injection(inlet, injection)?;

            let high_inlet = network.add_junction();
            let high_outlet = if shared_outlet {
                outlet
            } else {
                network.add_junction()
            };
            let high_flow = network.add_pipe(high_inlet, high_outlet, 1e4)?;
            network.set_pressure(high_inlet, Some(1e6))?;
            network.set_pressure(high_outlet, Some(0.0))?;

            network.evaluate()?;
            let actual = network.pipe_result(low_flow).unwrap().flow;
            assert!(
                (actual - injection).abs() <= 1e-10 * injection.abs(),
                "expected {injection} m³/s, got {actual} m³/s (shared outlet: {shared_outlet})"
            );
            near(
                network.junction_pressure(inlet).unwrap() / (resistance * injection),
                1.0,
            );
            near(network.pipe_result(high_flow).unwrap().flow, 100.0);
        }
    }
    Ok(())
}

#[test]
fn low_flow_iteration_continues_after_high_flow_is_balanced() -> Result<(), FluidError> {
    let mut network = PipeNetwork::new();
    let outlet = network.add_junction();
    let high_inlet = network.add_junction();
    let low_inlet = network.add_junction();
    network.set_pressure(outlet, Some(0.0))?;
    // The linear branch leaves a roundoff residual larger than the low flow.
    network.add_pipe(high_inlet, outlet, 3.0)?;
    network.set_injection(high_inlet, 102.4)?;
    // The mixed loss requires several updates to reach the 2 Pa solution.
    let low_flow = network.add_loss_pipe(
        low_inlet,
        outlet,
        PipeLoss {
            linear: 1e16,
            quadratic: 1e32,
        },
    )?;
    network.set_injection(low_inlet, 1e-16)?;

    network.evaluate()?;
    near(network.pipe_result(low_flow).unwrap().flow / 1e-16, 1.0);
    near(network.junction_pressure(low_inlet).unwrap(), 2.0);
    Ok(())
}

#[test]
fn dead_end_with_pressure_rise_balances_to_pressure_precision() -> Result<(), FluidError> {
    let mut network = PipeNetwork::new();
    let outlet = network.add_junction();
    let source = network.add_junction();
    let dead_end = network.add_junction();
    let resistance = 1e4;
    network.set_pressure(outlet, Some(0.0))?;
    network.set_injection(source, 100.0)?;
    network.add_pipe(source, outlet, resistance)?;
    let pipe = network.add_pipe(source, dead_end, resistance)?;
    network.set_pressure_rise(pipe, 0.1)?;

    network.evaluate()?;
    let result = network.pipe_result(pipe).unwrap();
    let pressure_precision = f64::EPSILON * 1e6;
    assert!((result.pressure_drop + 0.1).abs() <= pressure_precision);
    assert!(result.flow.abs() <= pressure_precision / resistance);
    Ok(())
}
