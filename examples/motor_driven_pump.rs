//! Match the torque of a DC motor to the load of a positive-displacement pump.

use engx::{circuitx, fluidx};
use std::error::Error;
use std::f64::consts::TAU;

const SUPPLY_VOLTAGE: f64 = 24.0;
const WIRE_RESISTANCE: f64 = 0.2;
const WINDING_RESISTANCE: f64 = 0.8;
const MOTOR_CONSTANT: f64 = 0.08; // N·m/A and V·s/rad in SI.
const PUMP_DISPLACEMENT: f64 = 2.0e-6; // m³/rad.

struct OperatingPoint {
    speed: f64,
    current: f64,
    pressure: f64,
    flow: f64,
}

impl OperatingPoint {
    fn torque_balance(&self) -> f64 {
        MOTOR_CONSTANT * self.current - PUMP_DISPLACEMENT * self.pressure
    }
}

fn main() -> Result<(), Box<dyn Error>> {
    let mut circuit = circuitx::Circuit::new();
    let ground = circuit.ground();
    let supply = circuit.add_node();
    let terminal = circuit.add_node();
    let emf_node = circuit.add_node();
    circuit.add_voltage_source(supply, ground, SUPPLY_VOLTAGE)?;
    circuit.add_resistor(supply, terminal, WIRE_RESISTANCE)?;
    let winding = circuit.add_resistor(terminal, emf_node, WINDING_RESISTANCE)?;
    let back_emf = circuit.add_voltage_source(emf_node, ground, 0.0)?;

    let mut network = fluidx::PipeNetwork::new();
    let discharge = network.add_junction();
    let tank = network.add_junction();
    network.set_pressure(tank, Some(0.0))?;
    let pipe = network.add_pipe(discharge, tank, 8.0e8)?;
    let restrictor = network.add_loss_pipe(
        discharge,
        tank,
        fluidx::PipeLoss {
            linear: 0.0,
            quadratic: 2.0e12,
        },
    )?;

    // Each trial shaft speed sets both the motor's back EMF and pump flow.
    // The solved current and discharge pressure set the two shaft torques.
    let mut solve_at = |speed| -> Result<OperatingPoint, Box<dyn Error>> {
        circuit.set_component(
            back_emf,
            circuitx::Component::VoltageSource(MOTOR_CONSTANT * speed),
        )?;
        circuit.evaluate()?;
        let current = circuit
            .branch_result(winding)
            .expect("solved circuit")
            .current;

        let flow = PUMP_DISPLACEMENT * speed;
        network.set_injection(discharge, flow)?;
        network.evaluate()?;
        let pressure = network
            .junction_pressure(discharge)
            .expect("solved network");
        let returned_flow = network.pipe_result(pipe).expect("solved pipe").flow
            + network
                .pipe_result(restrictor)
                .expect("solved restrictor")
                .flow;
        assert!((returned_flow - flow).abs() < 1e-12);
        Ok(OperatingPoint {
            speed,
            current,
            pressure,
            flow,
        })
    };

    let mut low = 0.0;
    let mut high = SUPPLY_VOLTAGE / MOTOR_CONSTANT;
    assert!(solve_at(low)?.torque_balance() > 0.0);
    assert!(solve_at(high)?.torque_balance() < 0.0);
    for _ in 0..40 {
        let mid = (low + high) / 2.0;
        if solve_at(mid)?.torque_balance() > 0.0 {
            low = mid;
        } else {
            high = mid;
        }
    }

    let point = solve_at((low + high) / 2.0)?;
    let electrical_power = SUPPLY_VOLTAGE * point.current;
    let resistive_loss = point.current.powi(2) * (WIRE_RESISTANCE + WINDING_RESISTANCE);
    let hydraulic_power = point.pressure * point.flow;
    assert!(point.torque_balance().abs() < 1e-9);
    assert!((electrical_power - resistive_loss - hydraulic_power).abs() < 1e-7);

    println!(
        "Shaft speed           {:>8.0} rpm",
        point.speed * 60.0 / TAU
    );
    println!("Motor current         {:>8.2} A", point.current);
    println!(
        "Discharge pressure    {:>8.1} kPa",
        point.pressure / 1_000.0
    );
    println!("Pump flow             {:>8.2} L/min", point.flow * 60_000.0);
    println!("Hydraulic power       {:>8.1} W", hydraulic_power);
    Ok(())
}
