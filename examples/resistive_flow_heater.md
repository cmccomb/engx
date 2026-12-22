# Resistive flow heater

A 24 V supply powers an inline resistive heater. Water flows through a
heated branch and an unheated bypass, then the two streams mix at the
outlet. The example asks how the heated stream and the mixed outlet
change temperature when the inlet pressure increases.

The electrical and hydraulic solves give the inputs to a steady energy
balance. All three pressure cases use the same heater power.

```text
circuitx --> heat delivered to water ----+
                                         +--> heated-stream temperature
fluidx ----> flow through heated branch -+               |
             flow through bypass ------------------------+--> mixed outlet
```

Run from the workspace checkout. [Rust source](resistive_flow_heater.rs)

```sh
cargo run --locked --example resistive_flow_heater
```

## 1. Find the heater power with circuitx

The supply drives current through 0.2 Ω of lead resistance and a 2.4 Ω
heater. The lead is outside the water path. Its electrical dissipation
belongs in the circuit power balance, while the temperature calculation
takes the absorbed power of the heater branch.

```text
                         current I -->
  supply o------[ lead, 0.2 ohm ]------[ heater, 2.4 ohm ]------o ground
         |                                                    |
         +-------------------[ 24 V supply ]-----------------+
```

The code runs `circuit.evaluate()` once and reads `branch_result(heater).power`.
With this series circuit, Ohm's law gives a hand check.

```text
I = 24 V / (0.2 ohm + 2.4 ohm) = 9.23 A

heater power  = I^2 * 2.4 ohm = 204.5 W
lead loss     = I^2 * 0.2 ohm =  17.0 W
supply power  = 24 V * I      = 221.5 W
```

The heater and lead have positive absorbed power. The source has negative
absorbed power because it delivers energy to the circuit. The program
negates the source branch result and checks that the delivered power
equals the two resistor losses. The heater's 204.5 W enters the water
energy balance.

## 2. Find the flow split with fluidx

The inlet feeds a common pipe, then the flow divides. The heated branch
and bypass share the split junction and the outlet junction. Because they
have the same endpoints, both branches see the same pressure drop. Each
pipe uses a linear pressure-flow law, `pressure drop = resistance * flow`.

```text
                                        Q_hot -->
                               +----[ heated pipe ]--------+
                               |                           |
inlet o----[ common feed ]-----o split                     o outlet
                               |                           |
                               +----[ bypass pipe ]--------+
                                        Q_bypass -->

Flow enters on the left and the two streams mix at the outlet.
```

| Pipe | Linear resistance (Pa·s/m³) |
| --- | ---: |
| Common feed | 5.0 × 10⁸ |
| Heated branch | 2.0 × 10⁹ |
| Bypass | 1.0 × 10⁹ |

The code sets the outlet to 0 Pa gauge. It sweeps inlet gauge pressure
through 5, 10, and 20 kPa, solving for the split pressure and all pipe
flows at each setting. The bypass has half the hydraulic resistance of
the heated branch, so it carries twice the flow at the common branch
pressure drop.

At the 10 kPa setting, the parallel branches have an equivalent resistance
of `(1 / R_hot + 1 / R_bypass)^(-1) = 6.67e8 Pa·s/m³`. With the feed pipe
in series, the total resistance is `1.17e9 Pa·s/m³`. The feed flow is
about `8.57e-6 m³/s`, or 0.514 L/min. The feed drops about 4.29 kPa, leaving
5.71 kPa at the split. The resulting flows are 0.171 L/min through the
heater and 0.343 L/min through the bypass. The example checks that the
branch flows sum to the feed flow.

## 3. Calculate the temperatures

Both branches enter at 20 °C. This model uses constant water properties
of 1,000 kg/m³ for density and 4,180 J/(kg·K) for specific heat. All the
heater's absorbed electrical power goes into the heated branch. The
bypass carries water at the inlet temperature.

For a steady flow of water, mass flow is density times volumetric flow.
The sensible temperature rise is the heat rate divided by the product
of mass flow and specific heat.

```text
m_hot = density * Q_hot

heater power = m_hot * specific heat * (T_hot - T_in)
T_hot        = T_in + heater power / (m_hot * specific heat)
```

At 10 kPa, 0.171 L/min in the heater branch corresponds to
`0.002857 kg/s`. Dividing 204.5 W by `0.002857 kg/s * 4,180 J/(kg K)`
gives a rise of about 17.12 K. The heated branch exits at 37.12 °C.

The two streams mix at the outlet. They have the same specific heat,
so conservation of energy gives a mass-flow-weighted temperature.

```text
T_mixed = (m_hot * T_hot + m_bypass * T_in) / (m_hot + m_bypass)

10 kPa case

hot stream at 37.12 C   -----+
                             +----> mixed stream at 25.71 C
bypass at 20.00 C       -----+
```

One third of the flow passes through the heater, so the mixed stream
warms by one third of the heated stream's rise. The program checks the
combined stream's heat gain using the independently solved feed flow.
It recovers the heater power to numerical tolerance.

## 4. Read the result

```text
Heater power (W)  204.5
Lead loss (W)     17.0

Inlet (kPa)  Heated (L/min)  Bypass (L/min)  Heated outlet (C)  Mixed outlet (C)
        5.0           0.086           0.171              54.25             31.42
       10.0           0.171           0.343              37.12             25.71
       20.0           0.343           0.686              28.56             22.85
```

Doubling the inlet pressure doubles the branch flows in this linear
network. The fixed heater power is then shared by twice as much mass
per second, which halves each outlet's temperature rise above 20 °C.
Use the heated outlet column to read the temperature before mixing and
the mixed outlet column to read the combined discharge.

## Model scope

The example uses an adiabatic steady energy balance and fixed electrical
and hydraulic resistances. It computes bulk water temperatures. It
idealizes the heater-to-water transfer as complete and the outlet mixing
as instantaneous. Hydraulic pressure losses set the flow only. At 10 kPa,
the inlet pressure power is about 0.086 W, compared with 204.5 W of
electrical heating delivered to the water.

The temperature-rise formula requires positive flow through the heater.
The example implements the energy balance at the solver handoff. A
separate thermal solver would be useful for a shared problem such as
solving uncertain temperatures throughout a thermal network or tracking
thermal storage over time. Here the heated and mixed temperatures follow
directly from the solved power, solved flow, and prescribed inlet temperature.

To explore the split, reduce `BYPASS_RESISTANCE` while holding inlet pressure
fixed. More flow travels through the bypass, which increases the drop
in the common feed and lowers the split pressure. The heater branch sees
less flow and leaves hotter. The mixed outlet cools because more water
shares the same heating power.
