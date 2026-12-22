# Linkage-loaded deck

A four-bar linkage positions a trolley on a 4 m deck. The trolley applies a
vertical load of 800 N. The deck transfers that load to a pin-jointed truss.
How much load reaches each end of the deck as the crank turns? How far
does the supporting truss displace at each position?

Each of the five crank angles is a separate static load case. The Rust
program passes a position and then a pair of forces between the solvers.

```text
crank angle
    |
    v
linkagex --> trolley x position --> framex
                                      |
                              left and right deck reactions
                                      |
                                      v
                                   trussx --> maximum truss displacement
```

Run from the workspace checkout. [Rust source](linkage_loaded_deck.rs)

```sh
cargo run --locked --example linkage_loaded_deck
```

## 1. Find the load position with linkagex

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

## 2. Find the deck reactions with framex

`deck_reactions(x)` builds a planar beam from A at `x = 0` to B at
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

The beam solve includes axial and bending stiffness using the area,
Young's modulus, and second moment of area in `BeamProperties`. Because
this deck is simply supported, the two vertical reactions also follow
from a free-body diagram alone. The code checks both balances.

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

## 3. Apply the deck reactions to the truss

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

## 4. Read the result

```text
Crank (deg)  Trolley x (m)  Deck left (N)  Deck right (N)  Truss deflection (mm)
         30          3.433          113.4           686.6                 0.0835
         60          3.250          150.0           650.0                 0.0727
         90          3.000          200.0           600.0                 0.0585
        120          2.750          250.0           550.0                 0.0452
        150          2.567          286.6           513.4                 0.0366
```

The deck columns are the reactions **on the deck**, before their signs are
reversed for the truss. The deflection column is the largest magnitude of
any truss joint displacement, converted from metres to millimetres. It
includes the effects of the trolley and truss self-weight. It measures
joint motion of the supporting truss. Deck deflection would come from
the planar frame's displacement at the trolley joint.

As the trolley moves left, the right mount carries less load and the
left mount carries more. The total load stays the same. For this truss
geometry, that redistribution reduces the maximum joint displacement
over the five reported cases.

## Model boundaries and variations

The deck is solved with fixed support locations for each pose. Information
passes from the linkage to the deck to the truss in that order. A model
that feeds truss deflection back into the deck would need a joint
compatibility condition between the two structural models. The static load case includes the trolley load and weight of the truss
bars. It treats the deck and linkage as massless and the trolley as
stationary at each sampled position.

- Double `TROLLEY_LOAD` to see both deck reactions double. The truss
  calculation still includes the same member weights.
- Add more crank angles between 0° and 180° to sample the selected
  assembly more finely. Keep the resulting trolley position inside the
  deck span.
- To inspect bending of the deck, read the trolley joint's vertical
  displacement after `deck.evaluate()`. This is a separate quantity from
  the truss displacement printed by the example.
