# EngX cookbook

Start with a single library to learn its inputs and results. Use the
integrated recipes to see how those results become inputs to other analyses.
Each runnable example checks a physical result independently of the solver.

## Integrated recipes

| Recipe | Solver handoff | Checks |
| --- | --- | --- |
| [Resistive flow heater](examples/resistive_flow_heater.md) | Electrical watts and pipe flows become heat input and fluid transport in a thermal network. | Circuit power, flow continuity, and steady and transient heat balance |
| [Linkage-loaded deck](examples/linkage_loaded_deck.md) | Mechanism position and a catalog cross-section define a frame load case. Frame reactions load a truss. | Force and moment balance, point-load bending, and truss support reactions |
| [Motor-driven pump](examples/motor_driven_pump.md) | Circuit current and hydraulic pressure determine the torque mismatch at each trial shaft speed. | Torque convergence and input-to-output power balance |

Run the integrated recipes from this repository with the commands in each
walkthrough. Each recipe identifies the handoff quantities, units, and
directions.

## Standalone cookbooks

| Library | Start here |
| --- | --- |
| [thermalx](https://github.com/cmccomb/thermalx/blob/main/COOKBOOK.md) | Heat loss through an enclosure and warm-up of a component |
| [framex](https://github.com/cmccomb/framex/blob/main/COOKBOOK.md) | Cantilever displacement and root moment |
| [trussx](https://github.com/cmccomb/trussx/blob/main/COOKBOOK.md) | Shortening of a compressed bar |
| [structural-shapes](https://github.com/cmccomb/structural-shapes/blob/main/COOKBOOK.md) | Select a catalog wide-flange section |
| [circuitx](https://github.com/cmccomb/circuitx/blob/main/COOKBOOK.md) | Loaded voltage divider |
| [linkagex](https://github.com/cmccomb/linkagex/blob/main/COOKBOOK.md) | Four-bar position sweep |
| [fluidx](https://github.com/cmccomb/fluidx/blob/main/COOKBOOK.md) | Flow split between parallel pipes |

## Recipe format

Use the headings **Problem**, **Run**, **Inputs and units**, **Expected
results**, **How it works**, and **Combine with EngX**. Include the exact
command and link to the Rust source. Show an independently checkable output
and identify the quantity the next solver receives.
