# circuitx

Modified nodal analysis for linear DC and sinusoidal AC circuits. Build
arbitrary grounded networks with resistors, inductors, capacitors, independent
sources, and voltage-controlled current or voltage sources.

## DC

```rust
use circuitx::Circuit;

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
# Ok::<(), circuitx::CircuitError>(())
```

Use ohms, amperes, volts, and watts. Branch currents are positive from start
to end, and branch voltage is start potential minus end potential. Float
detection and ideal-source constraint checks require a unique solution.
Successful model edits invalidate previous results.


## AC

Call `evaluate_ac(frequency_hz)` for an independent solution at each frequency.
Use a `VoltageSignal` or `CurrentSignal` with a complex RMS excitation and a
separate DC value. Ideal DC-only voltage sources are shorts in the AC model,
and DC-only current sources are opens. For DC analysis, capacitors are opens
and inductors are shorts. The AC solution reports absorbed complex power
`V * conj(I)`, in VA. The solver covers linear lumped networks in steady state.
[Modified nodal analysis](https://www.ee.iitb.ac.in/~sequel/sequel_manual_1.pdf#page=11)
