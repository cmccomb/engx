# Linkage-loaded deck

## Problem

A four-bar linkage positions a trolley on a 4 m deck. The trolley applies a
vertical load of 800 N. The deck transfers that load to a pin-jointed truss.
How much load reaches each end of the deck as the crank turns? How far
does the supporting truss displace at each position?

Each of the five crank angles is a separate static load case. The Rust
program passes a position and then a pair of forces between the solvers.

## Run

```sh
cargo run --locked --example linkage_loaded_deck
```

[Runnable Rust source](linkage_loaded_deck.rs)

## Inputs and units

| Input | Value |
| --- | --- |
| Four-bar ground and coupler, crank and rocker lengths | 3 m and 0.5 m, respectively |
| Crank angles | 30°, 60°, 90°, 120°, 150°. The solver uses radians. |
| Beam span, trolley load | 4 m, 800 N |
| Beam section, Young's modulus | Upright AISC W8X10, 200 GPa |
| Truss members | Default A36 steel pipes with self-weight |

## Expected results

| Crank (°) | Trolley x (m) | Deck left (N) | Deck right (N) | Trolley drop (mm) | Maximum truss displacement (mm) |
| --- | --- | --- | --- | --- | --- |
| 30 | 3.433 | 113.4 | 686.6 | 0.0985 | 0.0835 |
| 60 | 3.250 | 150.0 | 650.0 | 0.1545 | 0.0727 |
| 90 | 3.000 | 200.0 | 600.0 | 0.2340 | 0.0585 |
| 120 | 2.750 | 250.0 | 550.0 | 0.3072 | 0.0452 |
| 150 | 2.567 | 286.6 | 513.4 | 0.3518 | 0.0366 |

The deck reactions act upward on the beam. The corresponding forces act
downward on the truss. Trolley drop is measured relative to the deck
supports. The truss column reports the largest joint displacement magnitude.
The program checks the deck reactions against equilibrium, the trolley drop against a
closed-form beam result, and the truss reactions against the trolley load
and truss self-weight.

## How it works

```text
linkagex -- trolley position (m) --+
                                   +--> framex -- deck reactions (N) --> trussx
structural-shapes -- area and Ix --+
```

### 1. Find the load position with linkagex

`FourBar::new(3.0, 0.5, 3.0, 0.5)` specifies the ground, crank, coupler, and
rocker lengths in metres. The fixed pivots are O at `(0, 0)` and G at
`(3, 0)`. C is the crank tip. R is the rocker tip where the rocker meets
the coupler. The ground and coupler have the same length, as do the crank
and rocker, so the selected configuration forms a parallelogram.

```text
          C o---------------------o R
           /        coupler      /
    crank /                     / rocker
         /                     /
      O o---------------------o G
              fixed ground

Each short link is 0.5 m. The coupler and ground are each 3 m.
```

An input angle fixes C. The solver finds R by intersecting a circle of
radius 3 m about C with a circle of radius 0.5 m about G. Intersections can
lie on either side of the line from C to G. `Assembly::Left` selects the
parallelogram configuration for the five angles used here. The Rust loop
converts degrees to radians before it calls `solve`.

On this branch, the rocker points in the same direction as the input crank,
so the horizontal rocker-tip position has a simple independent check.

```text
x = 3 m + (0.5 m) cos(crank angle)

At 30 deg    x = 3.433 m
At 90 deg    x = 3.000 m
At 150 deg   x = 2.567 m
```

The example uses only `pose.rocker_tip[0]`. An idealized guide lets the
linkage set the trolley's horizontal position while the deck carries its
weight at `(x, 0)`. The rocker tip's vertical motion is absorbed by that
kinematic assumption. The load passed to the deck is a separate prescribed
800 N force.

### 2. Find the deck reactions with framex

`solve_deck(x, section)` builds a planar beam from A at `x = 0` to B at
`x = 4 m`. The pin at A restrains horizontal and vertical translation. The
roller at B restrains vertical translation. Both supports leave the beam
free to rotate. The trolley is a third joint between A and B so that the
load can be applied directly as a nodal force. The two beam elements share
the same rotation at that joint and act as a continuous deck.

```text
                              800 N
                                |
                                v
   A (pin)  o-------------------o------o  B (Y roller)
            ^                 trolley  ^
            |                          |
          R_left                    R_right

            x = 0          x from A    x = L = 4 m
```

The force is specified as `load(0.0, -800.0, 0.0)`, with global components
`[Fx, Fy, Mz]`. Negative Y is down. The helper reads the vertical component
at each support after `deck.evaluate()`. These reactions act **up on the
deck**.

An upright W8X10 from `structural-shapes` supplies the published area in m²
and horizontal centroidal `Ix` in m⁴. In the planar frame, that bending
axis corresponds to local z. Apply the 200 GPa elastic modulus separately.
The code checks the downward displacement at the trolley against
`P a² b² / (3 E I L)`, where `a = x` and `b = L - x`. The simply
supported vertical reactions follow directly from equilibrium.

```text
Sum of vertical forces       R_left + R_right = W
Sum of moments about A       R_right * L = W * x

So                           R_right = W * x / L
                             R_left  = W - R_right
```

Here `W = 800 N` and `L = 4 m`. At 90°, the trolley is 3 m from the left
end. The right support carries 600 N and the left carries 200 N. A trolley
closer to the right end has a larger moment arm about A, which increases
the right reaction.

### 3. Apply the deck reactions to the truss

The deck and truss touch at A and B. The two forces that act up on the deck
act down on the truss at those same points. That is why the example passes
`force(0.0, -left, 0.0)` and `force(0.0, -right, 0.0)` to `trussx`.

```text
     -R_left                   -R_right    forces on the truss
        |                           |
        v                           v
    A   o-------------------------o   B
         \  \                   /
          \     \              /
           \        \         /
            \           \    /
             o--------------o
             C              D
           base pin     base Y roller

The diagonal joins A to D. The base reactions act up at C and D.
```

| Joint | Position in metres | Role |
| --- | --- | --- |
| A | `(0, 0, 0)` | Left deck mount |
| B | `(4, 0, 0)` | Right deck mount |
| C | `(0.75, -2, 0)` | Pinned base |
| D | `(3.25, -2, 0)` | Base roller in Y |

The five bars are AB, AC, AD, BD, and CD. The model also restrains Z at
every joint so the planar geometry has planar displacement. `trussx`
solves for axial bar forces and joint displacements. It uses the spatial
bar solver from `framex` internally, while the earlier deck model uses
bending-capable beam elements through the planar `Frame` API.

The truss uses the default A36 steel pipes and standard gravity. The
20 mm outer radius and 2 mm wall give a cross-sectional area of
`pi * (20² - 18²)` mm². The five bars total about 14.59 m. With a density of
7,850 kg/m³, their mass is about 27.34 kg and their total weight is 268.1 N.
`trussx` adds half of each bar's weight at each of its endpoints. After adding the 800 N deck
load, the two base Y reactions should sum to about 1068.1 N in every load
case. The last assertion checks that sum using the mass returned by
`trussx`. The result uses the full-precision reaction and weight.

The deck is solved with fixed support locations for each pose. Information
passes from the linkage to the deck to the truss in that order. A model
that feeds truss deflection back into the deck would need a joint
compatibility condition between the two structural models. The static load case includes the trolley load and weight of the truss
bars. It treats the deck and linkage as massless and the trolley as
stationary at each sampled position.

## Combine with EngX

Choose a different AISC W section to compare trolley drop. At the same
crank angle the deck reactions stay fixed because the deck is simply
supported and the case carries the same trolley load. The
[structural-shapes cookbook](https://github.com/cmccomb/structural-shapes/blob/main/COOKBOOK.md)
shows how to choose a section by depth, stiffness, and mass per length.
