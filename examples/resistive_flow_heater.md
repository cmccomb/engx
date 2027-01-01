# Resistive flow heater

## Problem

A 24 V supply powers an inline resistive heater. Water splits between a
heated branch and an unheated bypass, then mixes at the outlet. Find how
inlet pressure affects element temperature, outlet temperature, and heat
loss to the room. Estimate element warm-up at one pressure.

## Run

```sh
cargo run --locked --example resistive_flow_heater
```

[Runnable Rust source](resistive_flow_heater.rs)

## Inputs and units

| Input | Value |
| --- | --- |
| Supply voltage, lead resistance, heater resistance | 24 V, 0.2 Ω, 2.4 Ω |
| Feed, heated-branch, and bypass resistances | 5e8, 2e9, and 1e9 Pa·s/m³ |
| Inlet and outlet gauge pressures | Inlet 5, 10, or 20 kPa. Outlet 0 Pa. |
| Water inlet and room temperature | 293.15 K (20 °C) |
| Water density and specific heat | 1,000 kg/m³ and 4,180 J/(kg·K) |
| Element-to-water and element-to-room conductances | 35 W/K and 2 W/K |
| Element heat capacity and warm-up step | 150 J/K and 0.25 s |

Temperatures are solved in kelvins and displayed in °C. The pipe network
solves volumetric flow in m³/s, which is displayed in L/min.

## Expected results

The heater absorbs 204.5 W. The lead dissipates a further 17.0 W outside
the thermal network.

| Inlet (kPa) | Heated flow (L/min) | Bypass (L/min) | Element (°C) | Heated outlet (°C) | Mixed outlet (°C) | Air loss (W) |
| --- | --- | --- | --- | --- | --- | --- |
| 5 | 0.086 | 0.171 | 48.80 | 44.60 | 28.20 | 57.60 |
| 10 | 0.171 | 0.343 | 38.75 | 33.98 | 24.66 | 37.51 |
| 20 | 0.343 | 0.686 | 32.63 | 27.50 | 22.50 | 25.25 |

At 10 kPa, the element reaches 36.59 °C after 30 s. With the supply set
to 0 V and the inlet pressure maintained, both coolant outlets are at 20 °C.
The program checks mass continuity, electrical power, the analytical
steady element temperature, and energy balance at every time step.

## How it works

```text
circuitx -- heater branch power in W -----------------------+
                                                            |
fluidx ---- heated and bypass flow in m³/s -------------> thermalx
                                                            |
                    element and outlet temperatures in K <--+
```

### Determine heat input with circuitx

The supply drives the lead and element in series. Current is about 9.23 A.
Read the heater branch's absorbed power and apply it to the element node.
Check that the supply delivers the sum of lead and heater dissipation.

### Determine water flow with fluidx

The feed pipe supplies a common split. The two branches share the pressure
drop from that split to the outlet. The heated branch has twice the bypass
resistance, so it carries half the bypass flow. Multiply each branch's
volumetric flow by density and specific heat to get its heat capacity rate
in W/K.

### Solve the temperatures with thermalx

The element exchanges heat with a well-mixed volume in the heated branch
and with the room. Both coolant paths carry energy to the mixed outlet.

```text
                            room (fixed T)
                                 ^
                              2 W/K
                                 |
                        powered element (150 J/K)
                                 |
                             35 W/K
                                 v
inlet (fixed T)  -- heated stream --> heated outlet -- heated stream --+
       |                                                              |
       +------------------------- bypass stream ----------------------+--> mixed outlet
```

At steady state, electrical heat equals the coolant enthalpy rise plus
heat lost to the room. For an independent check, combine the 35 W/K
conductance and heated stream capacity rate in series. At 10 kPa this
gives about 8.91 W/K from element to inlet water. The room path adds
2 W/K in parallel. The resulting element temperature rise is about
18.75 K and the time constant is about 13.75 s.

During warm-up, the same heat rates and the element's stored energy
close the balance at each step. This model uses prescribed material
properties and a fixed element-to-water conductance. The fluid volumes
mix instantaneously and pressure-driven flow is steady during warm-up.

## Combine with EngX

Change the pressure sweep to compare pump conditions, or change the
element heat capacity and observe how warm-up changes while the steady
temperatures stay fixed. The [motor-driven pump](motor_driven_pump.md)
shows how to obtain a flow condition from an electrical and mechanical
operating point. The [thermalx cookbook](https://github.com/cmccomb/thermalx/blob/main/COOKBOOK.md)
shows the thermal models on their own.
