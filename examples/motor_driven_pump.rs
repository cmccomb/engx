//! Match the torque of a DC motor to the load of a positive-displacement pump.
//!
//! Each trial shaft speed gives the motor a back EMF and the pump an injection rate.
//! The circuit and pipe solvers return current and pressure. Bisection uses those
//! results to find the speed where the shaft torques balance.
//!
//! ```text
//! trial speed --> motor current --> motor torque ---+
//!             +-> pump pressure --> pump torque ---+--> residual --> next trial
//! ```
//!
//! [Worked walkthrough and ASCII diagrams](https://github.com/cmccomb/engx/blob/main/examples/motor_driven_pump.md)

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
        // Motor torque is k * I. For an ideal pump, power balance gives
        // T * speed = pressure * flow, with flow = displacement * speed.
        MOTOR_CONSTANT * self.current - PUMP_DISPLACEMENT * self.pressure
    }
}

fn main() -> Result<(), Box<dyn Error>> {
    // The supply drives a single loop through both resistances and back EMF.
    // The voltage source at emf_node opposes the supply around the loop.
    let mut circuit = circuitx::Circuit::new();
    let ground = circuit.ground();
    let supply = circuit.add_node();
    let terminal = circuit.add_node();
    let emf_node = circuit.add_node();
    circuit.add_voltage_source(supply, ground, SUPPLY_VOLTAGE)?;
    circuit.add_resistor(supply, terminal, WIRE_RESISTANCE)?;
    let winding = circuit.add_resistor(terminal, emf_node, WINDING_RESISTANCE)?;
    let back_emf = circuit.add_voltage_source(emf_node, ground, 0.0)?;

    // The discharge feeds two parallel return branches. Ground the fluid
    // pressure at the tank so the discharge gauge pressure equals the pump pressure rise.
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

        // A positive-displacement pump supplies a known flow at this speed.
        // With that flow imposed, fluidx finds the pressure from the pipe losses.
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

    // At rest the motor has stall torque and the pump moves zero fluid.
    // At the no-load speed the back EMF equals the supply and motor torque is zero.
    let mut low = 0.0;
    let mut high = SUPPLY_VOLTAGE / MOTOR_CONSTANT;
    assert!(solve_at(low)?.torque_balance() > 0.0);
    assert!(solve_at(high)?.torque_balance() < 0.0);
    for _ in 0..40 {
        let mid = (low + high) / 2.0;
        // Positive residual means the motor can supply more torque than the load
        // requires at this speed. Advance the lower bound.
        if solve_at(mid)?.torque_balance() > 0.0 {
            low = mid;
        } else {
            high = mid;
        }
    }

    let point = solve_at((low + high) / 2.0)?;
    // The ideal shaft transfers the part of the electrical input that
    // remains after I^2 R heating to the liquid as pressure times flow.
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
