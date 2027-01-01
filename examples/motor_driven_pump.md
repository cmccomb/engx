# Motor-driven pump

## Problem

A 24 V DC motor and a positive-displacement pump share one shaft. The
running speed depends on the supply voltage and the hydraulic load. Motor current depends
on speed through back EMF. Pump flow depends on speed, and the return
pipes turn that flow into pressure and shaft load. The example finds the
steady speed where the motor torque equals the torque required by the pump.

At each trial speed, `circuitx` solves the electrical network and
`fluidx` solves the hydraulic network. A scalar bisection search uses
their results to pick the next speed.

## Run

```sh
cargo run --locked --example motor_driven_pump
```

[Runnable Rust source](motor_driven_pump.rs)

## Inputs and units

| Input | Value |
| --- | --- |
| Supply voltage, lead resistance, winding resistance | 24 V, 0.2 Ω, 0.8 Ω |
| Motor back-EMF and torque constant | 0.08 V·s/rad and 0.08 N·m/A |
| Pump displacement | 2e-6 m³/rad |
| Return network | Linear and quadratic resistance branches to a 0 Pa gauge tank |

## Expected results

The shaft settles near 248.05 rad/s, with 4.16 A of motor current and
166.2 kPa discharge pressure. The worked calculation below shows
the torque and power checks.

## How it works

```text
                                I (A)                  motor torque
trial speed ----> back EMF ----> circuitx ------------> T_motor ----+
     |                                                              |
     |                                                    T_motor - T_pump
     |                                                              |
     +----------> pump flow ---> fluidx ---------------> T_pump ----+
                                  p (Pa)                pump torque
                                          torque residual --> next trial
```

### 1. Build the motor circuit

The circuit models an ideal 24 V supply, 0.2 Ω of wiring resistance, and
0.8 Ω of winding resistance in series. An ideal voltage source at the
end of the winding represents the motor's back EMF. Its positive terminal
is at `emf_node` and its negative terminal is at ground. The voltage it
sets opposes the supply voltage around the loop.

```text
                   armature current I -->
  supply o----[ wire 0.2 ohm ]----o----[ winding 0.8 ohm ]----o emf_node
         |                     terminal                       |
         | +                                                  | +
      [ 24 V ]                                            [ E = k*w ]
         | -                                                  | -
         +------------------------ ground --------------------+
```

The trial shaft speed `w` is in rad/s. The motor constant `k = 0.08`
has two roles. It sets generated voltage in V·s/rad and produced torque
in N·m/A. The values are numerically equal in this ideal SI motor model.

```text
back EMF          E = k * w
voltage balance   24 V = I * (0.2 ohm + 0.8 ohm) + E
shaft torque      T_motor = k * I
```

`solve_at(w)` sets the back-EMF source with `set_component`, calls
`circuit.evaluate()`, and reads the **signed winding branch current**.
Positive current flows from `terminal` to `emf_node`. As the speed rises,
the back EMF increases, the voltage available across the resistors
decreases, and the motor produces less torque.

For example, at 150 rad/s the back EMF is 12 V. The remaining 12 V falls
across 1 Ω, giving 12 A and 0.96 N·m of motor torque. The circuit solver
produces that current. The voltage balance gives a separate hand check.

### 2. Build the return pipe network

The pump is modeled as an ideal flow source with displacement
`D = 2.0e-6 m³/rad`. At speed `w` it injects `Q = D * w` at the
discharge junction. Two parallel branches run back to a tank at
0 Pa gauge pressure. One branch has linear resistance. The other has a
quadratic loss coefficient.

```text
                   pump injection Q = D*w
                              |
                              v
  discharge (p)  o----[ linear pipe ]--------------o  tank (0 Pa gauge)
                  \                               /
                   +--[ quadratic restrictor ]---+

The two branches see the same pressure drop. Their flows sum to Q.
```

Let `p` be the pressure difference between discharge and tank. Since the
tank is at zero gauge pressure and both junctions are at the same
elevation, `p` is also the discharge gauge pressure. The branches obey
these loss laws for the forward flow in this example.

```text
linear pipe          p = R * Q_pipe       R = 8.0e8 Pa s/m^3
restrictor           p = K * Q_rest^2     K = 2.0e12 Pa s^2/m^6
flow conservation    Q = Q_pipe + Q_rest
```

The general quadratic pipe law in `fluidx` has a signed
`Q_rest * abs(Q_rest)` term. For forward flow the square above suffices.
The code uses `set_injection(discharge, Q)`, calls `network.evaluate()`,
and reads the resulting pressure with `junction_pressure(discharge)`.
The pressure at discharge is the unknown in this solve. The tank pressure
and the pump flow are specified separately. An assertion checks that
the branch flows add to the injected flow.

At 150 rad/s the pump injects 0.0003 m³/s, or 18 L/min. The solver finds
80 kPa at discharge. At that pressure the linear branch takes 6 L/min
and the restrictor takes 12 L/min. This check uses the same trial point as
the motor calculation above.

### 3. Convert pressure to shaft torque

An ideal pump transfers the mechanical power at its shaft to the fluid.
The motor and pump turn at the same speed.

```text
shaft power        P_shaft = T_pump * w
hydraulic power    P_hyd   = p * Q
pump flow          Q       = D * w

therefore          T_pump  = D * p
```

The product `D * p` has units N·m/rad, or N·m with radians treated as
dimensionless. It gives the resisting torque, including its zero-speed
limit. At the 150 rad/s trial, 80 kPa requires 0.16 N·m. Compare that
with the motor's 0.96 N·m. The residual is positive by 0.80 N·m, so the
trial speed is too low for steady operation.

### 4. Match the torques with bisection

The code stores both solutions in an `OperatingPoint`.
`torque_balance()` returns `k * I - D * p`, in N·m. This residual
is the quantity the outer search drives to zero.

| Trial | Motor torque | Pump torque | Residual |
| --- | ---: | ---: | ---: |
| 0 rad/s | 1.920 N·m | 0.000 N·m | +1.920 N·m |
| 150 rad/s | 0.960 N·m | 0.160 N·m | +0.800 N·m |
| 300 rad/s | 0.000 N·m | 0.433 N·m | −0.433 N·m |

At zero speed there is zero back EMF and zero pump flow. At 300 rad/s,
`24 V / k`, the back EMF equals the supply voltage, so the electrical
model gives zero current. The return network still requires pressure
at the flow associated with that trial. These endpoints bracket the
operating point. The code asserts that their torque residuals have
opposite signs.

For this model, motor torque decreases as the speed increases. Pump
torque increases because higher flow requires a larger pressure drop
through the return branches. At each step the code solves both models at
the midpoint. A positive residual raises the lower speed bound. A
negative residual lowers the upper speed bound. Forty halvings give a
final interval of about `3e-10 rad/s` for the 300 rad/s starting bracket.
The program solves both networks again at the midpoint of that interval.

### 5. Read the result and close the power balance

```text
Shaft speed               2369 rpm
Motor current             4.16 A
Discharge pressure       166.2 kPa
Pump flow                29.77 L/min
Hydraulic power           82.5 W
```

The shaft speed is about 248.05 rad/s, displayed as rpm using
`w * 60 / (2 * pi)`. The discharge pressure is displayed in kPa.
The flow is converted from m³/s to L/min by multiplying by 60,000.
At the solved pressure, about 12.47 L/min returns through the linear
branch and 17.30 L/min returns through the restrictor. The motor supplies about 0.3325 N·m at the shaft and the pump requires
the same torque.

The last two checks compare shaft torques and close the energy account.

```text
electrical input     24 V * I                   about 99.74 W
resistive heating    I^2 * (0.2 ohm + 0.8 ohm)  about 17.27 W
fluid power          p * Q                      about 82.47 W

electrical input = resistive heating + fluid power
```

The program checks the balance with the full-precision values before
rounding the numbers for display. The hydraulic power reported here
is the pump's output and is dissipated in the two return branches.

### Model boundaries and variations

This is a steady operating-point calculation with a constant motor
coefficient, an ideal fixed-displacement pump, and incompressible flow.
Wiring and winding resistance account for electrical heating. The pump
model assumes zero leakage and perfect mechanical-to-fluid power transfer.
Bisection is a numerical search over speeds. Each trial is an
independent steady solve of the electric circuit and hydraulic network.

- Increase `WIRE_RESISTANCE` to make more voltage drop in the wiring
  for a given current. The torque balance then occurs at a lower speed
  for this load.
- Increase the restrictor's quadratic coefficient to make that return
  branch carry less flow at a given pressure. The pump requires more
  pressure at a given speed and the steady speed drops.
- Change `PUMP_DISPLACEMENT` to see it affect both flow at a given speed
  and shaft torque at a given pressure. Keep the solver handoff in SI
  units and convert only for display.

## Combine with EngX

Use the operating flow and motor winding loss as inputs to a thermal
network. The [resistive flow heater](resistive_flow_heater.md) shows
how to hand circuit watts and fluid flow rates to `thermalx`.
