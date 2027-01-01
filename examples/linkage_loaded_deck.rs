//! Follow a trolley load from a four-bar pose through a beam deck to its supporting truss.
//!
//! Each crank angle gives a static load case. A catalog section sets the deck
//! stiffness. Deck reactions load a truss that includes its own weight.
//!
//! [Worked walkthrough and ASCII diagrams](https://github.com/cmccomb/engx/blob/main/examples/linkage_loaded_deck.md)

use engx::{framex, linkagex, structural_shapes, trussx};
use std::error::Error;

const SPAN: f64 = 4.0;
const TROLLEY_LOAD: f64 = 800.0;
const STEEL_MODULUS: f64 = 200e9;
const DECK_SECTION: structural_shapes::AiscSection = structural_shapes::AiscSection::W8X10;

struct DeckResponse {
    reactions: [f64; 2],
    trolley_drop: f64,
}

fn main() -> Result<(), Box<dyn Error>> {
    // Ground and coupler are both 3 m. Crank and rocker are both 0.5 m.
    let linkage = linkagex::FourBar::new(3.0, 0.5, 3.0, 0.5)?;

    let mut truss = trussx::Truss::new();
    // Mounts at deck level sit above two inset supports. The diagonal closes
    // the two triangles in the truss, which carries only axial member forces.
    let left_base = truss.add_pinned_joint(trussx::point(0.75, -2.0, 0.0));
    let right_base = truss.add_roller_joint(trussx::point(SPAN - 0.75, -2.0, 0.0), trussx::Axis::Y);
    let left_mount = truss.add_joint(trussx::point(0.0, 0.0, 0.0));
    let right_mount = truss.add_joint(trussx::point(SPAN, 0.0, 0.0));
    for (a, b) in [
        (left_base, right_base),
        (left_base, left_mount),
        (right_base, right_mount),
        (left_mount, right_mount),
        (left_mount, right_base),
    ] {
        truss.add_default_member(a, b)?;
    }
    truss.add_out_of_plane_support(trussx::Axis::Z);
    // trussx adds gravity during evaluate(). Keep the total weight here
    // as a separate check on the sum of the two base reactions.
    let truss_weight = truss.mass().expect("all bars have density") * -truss.gravity()[1];

    let section = framex::BeamProperties {
        elastic_modulus: STEEL_MODULUS,
        area: DECK_SECTION.area().value,
        // Catalog Ix is the horizontal centroidal axis of the upright beam.
        inertia: DECK_SECTION.moi_x().value,
    };
    println!("Deck section: {DECK_SECTION}");
    println!("Crank (deg)  Trolley x (m)  Deck left (N)  Deck right (N)  Trolley drop (mm)  Truss deflection (mm)");
    for angle in [30.0_f64, 60.0, 90.0, 120.0, 150.0] {
        // The Left branch gives the parallelogram for these five angles.
        // The trolley guide takes the rocker's x coordinate and carries the
        // vertical load directly on the deck.
        let pose = linkage.solve(angle.to_radians(), linkagex::Assembly::Left)?;
        let x = pose.rocker_tip[0];
        let deck = solve_deck(x, section)?;
        let [left, right] = deck.reactions;

        // The deck sees upward reactions. Its mounts load the truss downward.
        truss.set_load(left_mount, trussx::force(0.0, -left, 0.0))?;
        truss.set_load(right_mount, trussx::force(0.0, -right, 0.0))?;
        truss.evaluate()?;

        let base_reaction = truss.joint_reaction(left_base).expect("solved base").y
            + truss.joint_reaction(right_base).expect("solved base").y;
        assert!((base_reaction - TROLLEY_LOAD - truss_weight).abs() < 1e-8);
        // deflection() gives the largest displacement magnitude among truss joints.
        let deflection_mm = 1_000.0 * truss.deflection().expect("solved truss");
        let deck_mm = 1_000.0 * deck.trolley_drop;
        println!("{angle:11.0}  {x:13.3}  {left:13.1}  {right:14.1}  {deck_mm:17.4}  {deflection_mm:21.4}");
    }
    Ok(())
}

fn solve_deck(x: f64, section: framex::BeamProperties) -> Result<DeckResponse, framex::FrameError> {
    let mut deck = framex::Frame::new();
    // The pin fixes both in-plane translations. The right roller fixes Y.
    // Both supports allow rotation.
    let left = deck.add_pinned_joint(framex::point(0.0, 0.0))?;
    let right = deck.add_roller_joint(framex::point(SPAN, 0.0), framex::Axis::Y)?;
    // Split the beam at the trolley so the force can be applied at a joint.
    // Both elements share the trolley joint's rotation.
    let trolley = deck.add_joint(framex::point(x, 0.0))?;
    deck.add_member(left, trolley, section)?;
    deck.add_member(trolley, right, section)?;
    deck.set_load(trolley, framex::load(0.0, -TROLLEY_LOAD, 0.0))?;
    deck.evaluate()?;

    let left = deck.joint_reaction(left).expect("solved deck")[1];
    let right = deck.joint_reaction(right).expect("solved deck")[1];
    // Check vertical force balance and moment about the pin independently.
    assert!((left + right - TROLLEY_LOAD).abs() < 1e-8);
    assert!((right * SPAN - TROLLEY_LOAD * x).abs() < 1e-8);
    // For a simply supported span with a point load at a = x, b = L - a.
    let trolley_drop = -deck.joint_displacement(trolley).expect("solved deck")[1];
    let expected_drop = TROLLEY_LOAD * x.powi(2) * (SPAN - x).powi(2)
        / (3.0 * section.elastic_modulus * section.inertia * SPAN);
    assert!((trolley_drop - expected_drop).abs() < 1e-10);
    Ok(DeckResponse {
        reactions: [left, right],
        trolley_drop,
    })
}
