[![crates.io](https://img.shields.io/crates/v/circuitx.svg)](https://crates.io/crates/circuitx)
[![docs.rs](https://docs.rs/circuitx/badge.svg)](https://docs.rs/circuitx)

# circuitx

Linear DC and sinusoidal AC analysis of grounded electrical networks.

Rust **1.87+**.

## Quick start

```toml
[dependencies]
circuitx = "0.1"
```

```rust
use circuitx::Circuit;

fn main() -> Result<(), circuitx::CircuitError> {
    let mut circuit = Circuit::new();
    let ground = circuit.ground();
    let supply = circuit.add_node();
    let output = circuit.add_node();
    let source = circuit.add_voltage_source(supply, ground, 12.0)?;
    circuit.add_resistor(supply, output, 1_000.0)?;
    circuit.add_resistor(output, ground, 2_000.0)?;
    circuit.evaluate()?;

    assert!((circuit.node_voltage(output).unwrap() - 8.0).abs() < 1e-12);
    assert!((circuit.branch_result(source).unwrap().power + 0.048).abs() < 1e-12);
    Ok(())
}
```

## Capabilities

- Model resistors, inductors, capacitors, independent voltage and current
  sources, and voltage-controlled sources using modified nodal analysis.
- Solve DC with `evaluate()` and sinusoidal steady state with
  `evaluate_ac(frequency_hz)`. AC signal sources take complex RMS phasors
  and separate DC values.
- Read node voltages, branch currents, and absorbed power. Branch current is
  positive from start to end. Branch voltage is start potential minus end
  potential. AC complex power is `V * conj(I)` in VA.

The DC model treats capacitors as opens and inductors as shorts. In the
AC model, ideal DC-only voltage sources are shorts and DC-only current
sources are opens. A solve requires a unique solution. Successful edits
invalidate cached DC results.

## Examples

The engx motor-driven pump example uses circuitx armature current to compute motor torque. [Example source](https://github.com/cmccomb/engx/blob/main/examples/motor_driven_pump.rs)

## Reference

- [API documentation](https://docs.rs/circuitx)
- [Source](https://github.com/cmccomb/engx/tree/main/crates/circuitx)
- [engx workspace](https://github.com/cmccomb/engx)
- [Modified nodal analysis](https://www.ee.iitb.ac.in/~sequel/sequel_manual_1.pdf#page=11)

## License

[MIT](https://github.com/cmccomb/engx/blob/main/crates/circuitx/LICENSE)
