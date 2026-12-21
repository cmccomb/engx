use framex::{load, point, Axis, BeamProperties, Frame, FrameError};

const BEAM: BeamProperties = BeamProperties {
    elastic_modulus: 200e9,
    area: 0.01,
    inertia: 8e-6,
};

fn near(actual: f64, expected: f64) {
    assert!(
        (actual - expected).abs() <= 1e-9 * expected.abs().max(1.0),
        "expected {expected}, got {actual}"
    );
}

#[test]
fn cantilever_recovers_analytical_displacement_rotation_and_actions() -> Result<(), FrameError> {
    let mut frame = Frame::new();
    let length: f64 = 3.0;
    let root = frame.add_fixed_joint(point(0.0, 0.0))?;
    let tip = frame.add_joint(point(length, 0.0))?;
    let beam = frame.add_member(root, tip, BEAM)?;
    let (axial, transverse, moment) = (400.0, -2_000.0, -500.0);
    frame.set_load(tip, load(axial, transverse, moment))?;
    frame.evaluate()?;

    let ei = BEAM.elastic_modulus * BEAM.inertia;
    let [x, y, rz] = frame.joint_displacement(tip).unwrap();
    near(x, axial * length / (BEAM.elastic_modulus * BEAM.area));
    near(
        y,
        transverse * length.powi(3) / (3.0 * ei) + moment * length.powi(2) / (2.0 * ei),
    );
    near(
        rz,
        transverse * length.powi(2) / (2.0 * ei) + moment * length / ei,
    );
    let [rx, ry, rm] = frame.joint_reaction(root).unwrap();
    near(rx, -axial);
    near(ry, -transverse);
    near(rm, -transverse * length - moment);
    let [start, end] = frame.member_end_forces(beam).unwrap();
    for (actual, expected) in start
        .into_iter()
        .chain(end)
        .zip([rx, ry, rm, axial, transverse, moment])
    {
        near(actual, expected);
    }
    Ok(())
}

#[test]
fn simply_supported_uniform_load_matches_slope_and_reactions() -> Result<(), FrameError> {
    let mut frame = Frame::new();
    let length: f64 = 6.0;
    let start = frame.add_pinned_joint(point(0.0, 0.0))?;
    let end = frame.add_roller_joint(point(length, 0.0), Axis::Y)?;
    let beam = frame.add_member(start, end, BEAM)?;
    let q = -750.0;
    frame.set_uniform_load(beam, [0.0, q])?;
    frame.evaluate()?;

    let slope = q * length.powi(3) / (24.0 * BEAM.elastic_modulus * BEAM.inertia);
    near(frame.joint_displacement(start).unwrap()[2], slope);
    near(frame.joint_displacement(end).unwrap()[2], -slope);
    for joint in [start, end] {
        near(frame.joint_reaction(joint).unwrap()[1], -q * length / 2.0);
    }
    for end in frame.member_end_forces(beam).unwrap() {
        near(end[1], -q * length / 2.0);
        near(end[2], 0.0);
    }
    Ok(())
}

#[test]
fn inclined_brace_transforms_axial_force_and_stiffens_portal_frame() -> Result<(), FrameError> {
    let mut frame = Frame::new();
    let left = frame.add_fixed_joint(point(0.0, 0.0))?;
    let right = frame.add_fixed_joint(point(4.0, 0.0))?;
    let top_left = frame.add_joint(point(0.0, 3.0))?;
    let top_right = frame.add_joint(point(4.0, 3.0))?;
    for (a, b) in [(left, top_left), (top_left, top_right), (right, top_right)] {
        frame.add_member(a, b, BEAM)?;
    }
    frame.set_load(top_right, load(500.0, 0.0, 0.0))?;
    frame.evaluate()?;
    let drift = frame.joint_displacement(top_right).unwrap()[0];
    let brace = frame.add_bar(left, top_right, BEAM.elastic_modulus, BEAM.area)?;
    assert_eq!(frame.joint_displacement(top_right), None);
    frame.evaluate()?;

    let [x, y, _] = frame.joint_displacement(top_right).unwrap();
    assert!(x > 0.0 && x < drift);
    let tension = BEAM.elastic_modulus * BEAM.area / 5.0 * (0.8 * x + 0.6 * y);
    let [[sx, sy, sm], [ex, ey, em]] = frame.member_end_forces(brace).unwrap();
    near(sx, -tension);
    near(ex, tension);
    for action in [sy, sm, ey, em] {
        near(action, 0.0);
    }
    let [lx, ly, lm] = frame.joint_reaction(left).unwrap();
    let [rx, ry, rm] = frame.joint_reaction(right).unwrap();
    near(lx + rx, -500.0);
    near(ly + ry, 0.0);
    near(lm + rm + 4.0 * ry, 3.0 * 500.0);
    Ok(())
}

#[test]
fn bar_only_joints_skip_rotation_and_invalid_edits_preserve_results() -> Result<(), FrameError> {
    let mut frame = Frame::new();
    let start = frame.add_pinned_joint(point(0.0, 0.0))?;
    let end = frame.add_roller_joint(point(2.0, 0.0), Axis::Y)?;
    let bar = frame.add_bar(start, end, BEAM.elastic_modulus, BEAM.area)?;
    frame.set_load(end, load(1_000.0, 0.0, 0.0))?;
    frame.evaluate()?;
    let displacement = frame.joint_displacement(end).unwrap();
    near(
        displacement[0],
        2_000.0 / (BEAM.elastic_modulus * BEAM.area),
    );
    assert_eq!(
        frame.move_joint(end, point(0.0, 0.0)),
        Err(FrameError::InvalidLength)
    );
    assert_eq!(
        frame.set_uniform_load(bar, [0.0, 1.0]),
        Err(FrameError::TransverseBarLoad)
    );
    assert_eq!(frame.joint_displacement(end), Some(displacement));
    frame.set_load(end, load(1_000.0, 0.0, 1.0))?;
    assert_eq!(frame.evaluate(), Err(FrameError::UnsupportedMoment(end)));
    assert_eq!(frame.joint_displacement(end), None);
    Ok(())
}

#[test]
fn inclined_pin_supported_beam_detects_rigid_rotation() -> Result<(), FrameError> {
    let mut frame = Frame::new();
    let start = frame.add_pinned_joint(point(0.0, 0.0))?;
    let end = frame.add_joint(point(4.0, 3.0))?;
    frame.add_member(start, end, BEAM)?;
    assert_eq!(frame.evaluate(), Err(FrameError::Unstable));
    Ok(())
}
