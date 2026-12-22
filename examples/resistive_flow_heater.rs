//! Predict the outlet temperature of a resistive heater and its unheated bypass.
//!
//! circuitx solves for the electrical power absorbed by the heater. fluidx
//! solves for the flow through each branch. A steady energy balance converts
//! heater power and mass flow into outlet temperatures.
//!
//! ```text
//! circuitx --> heater power ----+--> heated-stream temperature
//! fluidx ----> heated flow -----+              |
//!              bypass flow -------------------+--> mixed outlet temperature
//! ```
//!
//! [Worked walkthrough and ASCII diagrams](https://github.com/cmccomb/engx/blob/main/examples/resistive_flow_heater.md)

use engx::{circuitx, fluidx};
use std::error::Error;

const SUPPLY_VOLTAGE: f64 = 24.0;
const LEAD_RESISTANCE: f64 = 0.2; // ohm
const HEATER_RESISTANCE: f64 = 2.4; // ohm

const FEED_RESISTANCE: f64 = 5.0e8; // Pa s/m³
const HEATED_BRANCH_RESISTANCE: f64 = 2.0e9; // Pa s/m³
const BYPASS_RESISTANCE: f64 = 1.0e9; // Pa s/m³

const INLET_TEMPERATURE: f64 = 20.0; // °C
const WATER_DENSITY: f64 = 1_000.0; // kg/m³
const WATER_SPECIFIC_HEAT: f64 = 4_180.0; // J/(kg K)
const FLOW_TO_LITERS_PER_MINUTE: f64 = 60_000.0; // from m³/s

fn main() -> Result<(), Box<dyn Error>> {
    let mut circuit = circuitx::Circuit::new();
    let ground = circuit.ground();
    let supply = circuit.add_node();
    let heater_terminal = circuit.add_node();
    let source = circuit.add_voltage_source(supply, ground, SUPPLY_VOLTAGE)?;
    let lead = circuit.add_resistor(supply, heater_terminal, LEAD_RESISTANCE)?;
    let heater = circuit.add_resistor(heater_terminal, ground, HEATER_RESISTANCE)?;
    circuit.evaluate()?;

    // The lead dissipates power outside the water path. The heater's own
    // absorbed branch power is the thermal input to the heated stream.
    let heater_power = circuit.branch_result(heater).expect("solved heater").power;
    let lead_power = circuit.branch_result(lead).expect("solved lead").power;
    let supply_power = -circuit.branch_result(source).expect("solved supply").power;
    assert!((supply_power - lead_power - heater_power).abs() < 1e-9);

    let mut network = fluidx::PipeNetwork::new();
    let inlet = network.add_junction();
    let split = network.add_junction();
    let outlet = network.add_junction();
    let feed = network.add_pipe(inlet, split, FEED_RESISTANCE)?;
    let heated_branch = network.add_pipe(split, outlet, HEATED_BRANCH_RESISTANCE)?;
    let bypass = network.add_pipe(split, outlet, BYPASS_RESISTANCE)?;
    network.set_pressure(outlet, Some(0.0))?;

    println!("Heater power (W)  {heater_power:.1}");
    println!("Lead loss (W)     {lead_power:.1}");
    println!();
    println!("Inlet (kPa)  Heated (L/min)  Bypass (L/min)  Heated outlet (C)  Mixed outlet (C)");

    for inlet_pressure in [5_000.0, 10_000.0, 20_000.0] {
        // The pressure drop of the common feed changes the pressure at the
        // split. The network solve determines both branch flows together.
        network.set_pressure(inlet, Some(inlet_pressure))?;
        network.evaluate()?;
        let total_flow = network.pipe_result(feed).expect("solved feed").flow;
        let heated_flow = network
            .pipe_result(heated_branch)
            .expect("solved heated branch")
            .flow;
        let bypass_flow = network.pipe_result(bypass).expect("solved bypass").flow;
        if !(total_flow > 0.0 && heated_flow > 0.0 && bypass_flow >= 0.0) {
            return Err(
                "The heater model requires positive feed and heated flow, with a nonnegative bypass."
                    .into(),
            );
        }
        assert!((total_flow - heated_flow - bypass_flow).abs() < 1e-9 * total_flow);

        // First warm the heated branch. Then mix it with the bypass, using
        // each stream's mass flow as its weight in the outlet temperature.
        let heated_mass_flow = WATER_DENSITY * heated_flow;
        let bypass_mass_flow = WATER_DENSITY * bypass_flow;
        let heated_outlet =
            INLET_TEMPERATURE + heater_power / (heated_mass_flow * WATER_SPECIFIC_HEAT);
        let mixed_outlet = (heated_mass_flow * heated_outlet
            + bypass_mass_flow * INLET_TEMPERATURE)
            / (heated_mass_flow + bypass_mass_flow);

        // The enthalpy rise of the whole feed recovers the electrical heat
        // delivered to the water after the two streams mix.
        let mixed_heat =
            WATER_DENSITY * total_flow * WATER_SPECIFIC_HEAT * (mixed_outlet - INLET_TEMPERATURE);
        assert!((mixed_heat - heater_power).abs() < 1e-8 * heater_power);

        println!(
            "{:11.1}  {:14.3}  {:14.3}  {heated_outlet:17.2}  {mixed_outlet:16.2}",
            inlet_pressure / 1_000.0,
            heated_flow * FLOW_TO_LITERS_PER_MINUTE,
            bypass_flow * FLOW_TO_LITERS_PER_MINUTE,
        );
    }

    Ok(())
}
