//! Predict heater and coolant temperatures using circuit power, pipe flows, and a thermal network.
//!
//! [Cookbook recipe](https://github.com/cmccomb/engx/blob/main/examples/resistive_flow_heater.md)

use engx::{circuitx, fluidx, thermalx};
use std::error::Error;

const SUPPLY_VOLTAGE: f64 = 24.0;
const LEAD_RESISTANCE: f64 = 0.2; // Ω
const HEATER_RESISTANCE: f64 = 2.4; // Ω

const FEED_RESISTANCE: f64 = 5.0e8; // Pa s/m³
const HEATED_BRANCH_RESISTANCE: f64 = 2.0e9; // Pa s/m³
const BYPASS_RESISTANCE: f64 = 1.0e9; // Pa s/m³

const KELVIN_OFFSET: f64 = 273.15;
const INLET_TEMPERATURE: f64 = 293.15; // K
const AMBIENT_TEMPERATURE: f64 = 293.15; // K
const WATER_DENSITY: f64 = 1_000.0; // kg/m³
const WATER_SPECIFIC_HEAT: f64 = 4_180.0; // J/(kg K)
const ELEMENT_TO_WATER: f64 = 35.0; // W/K
const ELEMENT_TO_AMBIENT: f64 = 2.0; // W/K
const ELEMENT_CAPACITY: f64 = 150.0; // J/K
const FLOW_TO_LITERS_PER_MINUTE: f64 = 60_000.0;

fn main() -> Result<(), Box<dyn Error>> {
    let (heater_power, lead_power) = circuit_power(SUPPLY_VOLTAGE)?;
    let (unpowered_heat, _) = circuit_power(0.0)?;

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
    println!("Inlet kPa  Heated L/min  Bypass L/min  Element °C  Heated outlet °C  Mixed outlet °C  Air loss W");

    let mut warm_up_c = 0.0;
    for inlet_pressure in [5_000.0, 10_000.0, 20_000.0] {
        network.set_pressure(inlet, Some(inlet_pressure))?;
        network.evaluate()?;
        let total_flow = network.pipe_result(feed).expect("solved feed").flow;
        let heated_flow = network
            .pipe_result(heated_branch)
            .expect("solved heater")
            .flow;
        let bypass_flow = network.pipe_result(bypass).expect("solved bypass").flow;
        if !(total_flow > 0.0 && heated_flow > 0.0 && bypass_flow >= 0.0) {
            return Err(
                "The model needs positive feed and heated flow and nonnegative bypass flow.".into(),
            );
        }
        assert!((total_flow - heated_flow - bypass_flow).abs() < 1e-9 * total_flow);

        let mut thermal = HeaterThermal::new(heated_flow, bypass_flow)?;
        thermal
            .network
            .set_heat_input(thermal.element, heater_power)?;
        let steady = thermal.network.solve_steady()?;
        thermal.check_balance(&steady, total_flow, heater_power, 0.0);

        let element_k = steady.temperature(thermal.element).unwrap();
        let heated_k = steady.temperature(thermal.heated_outlet).unwrap();
        let mixed_k = steady.temperature(thermal.mixed_outlet).unwrap();
        let to_water = 1.0 / (1.0 / ELEMENT_TO_WATER + 1.0 / heat_capacity_rate(heated_flow));
        let expected_element = (heater_power
            + to_water * INLET_TEMPERATURE
            + ELEMENT_TO_AMBIENT * AMBIENT_TEMPERATURE)
            / (to_water + ELEMENT_TO_AMBIENT);
        assert!((element_k - expected_element).abs() < 1e-8);

        println!(
            "{:9.1}  {:12.3}  {:12.3}  {:10.2}  {:16.2}  {:15.2}  {:10.2}",
            inlet_pressure / 1_000.0,
            heated_flow * FLOW_TO_LITERS_PER_MINUTE,
            bypass_flow * FLOW_TO_LITERS_PER_MINUTE,
            element_k - KELVIN_OFFSET,
            heated_k - KELVIN_OFFSET,
            mixed_k - KELVIN_OFFSET,
            steady.link_heat_rate(thermal.ambient_link).unwrap(),
        );

        if inlet_pressure == 10_000.0 {
            thermal
                .network
                .set_heat_input(thermal.element, unpowered_heat)?;
            let unpowered = thermal.network.solve_steady()?;
            thermal.check_balance(&unpowered, total_flow, 0.0, 0.0);
            for outlet in [thermal.heated_outlet, thermal.mixed_outlet] {
                assert!((unpowered.temperature(outlet).unwrap() - INLET_TEMPERATURE).abs() < 1e-9);
            }
            thermal
                .network
                .set_heat_input(thermal.element, heater_power)?;
            let initial_k = unpowered.temperature(thermal.element).unwrap();
            let warm_up_k = thermal.warm_up(unpowered, total_flow, heater_power)?;
            let time_constant = ELEMENT_CAPACITY / (to_water + ELEMENT_TO_AMBIENT);
            let ideal_warm_up = element_k + (initial_k - element_k) * (-30.0 / time_constant).exp();
            assert!((warm_up_k - ideal_warm_up).abs() < 0.1);
            warm_up_c = warm_up_k - KELVIN_OFFSET;
        }
    }
    println!("At 10 kPa, the element reaches {warm_up_c:.2} °C after 30 s.");
    Ok(())
}

fn circuit_power(voltage: f64) -> Result<(f64, f64), circuitx::CircuitError> {
    let mut circuit = circuitx::Circuit::new();
    let ground = circuit.ground();
    let supply = circuit.add_node();
    let heater_terminal = circuit.add_node();
    let source = circuit.add_voltage_source(supply, ground, voltage)?;
    let lead = circuit.add_resistor(supply, heater_terminal, LEAD_RESISTANCE)?;
    let heater = circuit.add_resistor(heater_terminal, ground, HEATER_RESISTANCE)?;
    circuit.evaluate()?;

    let heater_power = circuit.branch_result(heater).expect("solved heater").power;
    let lead_power = circuit.branch_result(lead).expect("solved lead").power;
    let supply_power = -circuit.branch_result(source).expect("solved supply").power;
    assert!((supply_power - lead_power - heater_power).abs() < 1e-9);
    Ok((heater_power, lead_power))
}

fn heat_capacity_rate(flow: f64) -> f64 {
    WATER_DENSITY * WATER_SPECIFIC_HEAT * flow
}

struct HeaterThermal {
    network: thermalx::ThermalNetwork,
    element: thermalx::NodeId,
    heated_outlet: thermalx::NodeId,
    mixed_outlet: thermalx::NodeId,
    ambient_link: thermalx::LinkId,
}

impl HeaterThermal {
    fn new(heated_flow: f64, bypass_flow: f64) -> Result<Self, thermalx::ThermalError> {
        let mut network = thermalx::ThermalNetwork::new();
        let inlet = network.add_fixed_node(INLET_TEMPERATURE)?;
        let ambient = network.add_fixed_node(AMBIENT_TEMPERATURE)?;
        let element = network.add_node();
        let heated_outlet = network.add_node();
        let mixed_outlet = network.add_node();

        network.set_heat_capacity(element, ELEMENT_CAPACITY)?;
        network.add_conductance(element, heated_outlet, ELEMENT_TO_WATER)?;
        let ambient_link = network.add_conductance(element, ambient, ELEMENT_TO_AMBIENT)?;
        network.add_advection(inlet, heated_outlet, heat_capacity_rate(heated_flow))?;
        network.add_advection(heated_outlet, mixed_outlet, heat_capacity_rate(heated_flow))?;
        network.add_advection(inlet, mixed_outlet, heat_capacity_rate(bypass_flow))?;

        Ok(Self {
            network,
            element,
            heated_outlet,
            mixed_outlet,
            ambient_link,
        })
    }

    fn warm_up(
        &self,
        mut field: thermalx::ThermalSolution,
        total_flow: f64,
        heater_power: f64,
    ) -> Result<f64, thermalx::ThermalError> {
        let time_step = 0.25;
        for _ in 0..120 {
            let next = self.network.step(field.temperatures(), time_step)?;
            let stored = ELEMENT_CAPACITY
                * (next.temperature(self.element).unwrap()
                    - field.temperature(self.element).unwrap())
                / time_step;
            self.check_balance(&next, total_flow, heater_power, stored);
            field = next;
        }
        Ok(field.temperature(self.element).unwrap())
    }

    fn check_balance(
        &self,
        result: &thermalx::ThermalSolution,
        total_flow: f64,
        heater_power: f64,
        stored_power: f64,
    ) {
        let mixed = result.temperature(self.mixed_outlet).unwrap();
        let coolant_power = heat_capacity_rate(total_flow) * (mixed - INLET_TEMPERATURE);
        let ambient_power = result.link_heat_rate(self.ambient_link).unwrap();
        assert!(
            (heater_power - coolant_power - ambient_power - stored_power).abs()
                <= (1e-8 * heater_power.abs()).max(1e-9)
        );
    }
}
