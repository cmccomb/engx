use framex::{BeamProperties3, Frame3, FrameError};

const BEAM: BeamProperties3 = BeamProperties3 {
    elastic_modulus: 200e9,
    shear_modulus: 80e9,
    area: 0.01,
    inertia_y: 4e-6,
    inertia_z: 8e-6,
    torsion_constant: 1e-6,
};

fn near(actual: f64, expected: f64) {
    assert!(
        (actual - expected).abs() <= 1e-9 * expected.abs().max(1.0),
        "expected {expected}, got {actual}"
    );
}

#[test]
fn cantilever_couples_each_bending_axis_and_resists_torsion() -> Result<(), FrameError> {
    let mut frame = Frame3::new();
    let length: f64 = 3.0;
    let base = frame.add_fixed_joint([0.0; 3])?;
    let tip = frame.add_joint([length, 0.0, 0.0])?;
    let member = frame.add_member(base, tip, BEAM, [0.0, 0.0, 1.0])?;
    let end_load = [400.0, 700.0, -900.0, 200.0, 120.0, 50.0];
    frame.set_load(tip, end_load)?;
    frame.evaluate()?;
    let [fx, fy, fz, mx, my, mz] = end_load;
    let eiy = BEAM.elastic_modulus * BEAM.inertia_y;
    let eiz = BEAM.elastic_modulus * BEAM.inertia_z;
    let expected = [
        fx * length / (BEAM.elastic_modulus * BEAM.area),
        fy * length.powi(3) / (3.0 * eiz) + mz * length.powi(2) / (2.0 * eiz),
        fz * length.powi(3) / (3.0 * eiy) - my * length.powi(2) / (2.0 * eiy),
        mx * length / (BEAM.shear_modulus * BEAM.torsion_constant),
        -fz * length.powi(2) / (2.0 * eiy) + my * length / eiy,
        fy * length.powi(2) / (2.0 * eiz) + mz * length / eiz,
    ];
    let [start, end] = frame.member_end_forces(member).unwrap();
    let base_reaction = [-fx, -fy, -fz, -mx, -my + fz * length, -mz - fy * length];
    for i in 0..6 {
        near(frame.joint_displacement(tip).unwrap()[i], expected[i]);
        near(frame.joint_reaction(base).unwrap()[i], base_reaction[i]);
        near(start[i], base_reaction[i]);
        near(end[i], end_load[i]);
    }
    Ok(())
}

#[test]
fn released_oblique_torsion_is_inactive_but_transverse_loading_solves() -> Result<(), FrameError> {
    let mut frame = Frame3::new();
    let base = frame.add_fixed_joint([0.0; 3])?;
    let tip = frame.add_joint([3.0, 4.0, 0.0])?;
    let member = frame.add_member(base, tip, BEAM, [0.0, 0.0, 1.0])?;
    frame.set_end_releases(member, [[false; 3], [true, false, false]])?;
    frame.set_load(tip, [0.0, 0.0, 1_000.0, 0.0, 0.0, 0.0])?;
    frame.evaluate()?;
    near(
        frame.joint_displacement(tip).unwrap()[2],
        1_000.0 * 125.0 / (3.0 * BEAM.elastic_modulus * BEAM.inertia_y),
    );
    near(frame.member_end_forces(member).unwrap()[1][3], 0.0);
    frame.set_load(tip, [0.0, 0.0, 0.0, 3.0, 4.0, 0.0])?;
    assert_eq!(frame.evaluate(), Err(FrameError::UnsupportedMoment(tip)));
    Ok(())
}

#[test]
fn pin_ended_beam_carries_uniform_load_with_zero_end_bending() -> Result<(), FrameError> {
    let mut frame = Frame3::new();
    let a = frame.add_pinned_joint([0.0; 3])?;
    let b = frame.add_pinned_joint([5.0, 0.0, 0.0])?;
    let member = frame.add_member(a, b, BEAM, [0.0, 0.0, 1.0])?;
    frame.set_end_releases(member, [[true; 3]; 2])?;
    frame.set_uniform_load(member, [0.0, 0.0, -20.0, 0.0])?;
    frame.evaluate()?;
    for (joint, force) in [a, b]
        .into_iter()
        .zip(frame.member_end_forces(member).unwrap())
    {
        near(frame.joint_reaction(joint).unwrap()[2], 50.0);
        near(force[2], 50.0);
        near(force[4], 0.0);
    }
    Ok(())
}

#[test]
fn prescribed_motion_and_reaction_follow_skew_support_axes() -> Result<(), FrameError> {
    let mut frame = Frame3::new();
    let a = frame.add_pinned_joint([0.0; 3])?;
    let b = frame.add_pinned_joint([3.0, 4.0, 0.0])?;
    let bar = frame.add_bar(a, b, BEAM.elastic_modulus, BEAM.area)?;
    frame.set_support_axes(b, [3.0, 4.0, 0.0], [0.0, 0.0, 1.0])?;
    frame.set_prescribed(b, [Some(0.001), Some(0.0), Some(0.0), None, None, None])?;
    frame.evaluate()?;
    let force = BEAM.elastic_modulus * BEAM.area * 0.001 / 5.0;
    near(frame.joint_displacement(b).unwrap()[0], 0.0006);
    near(frame.joint_reaction(b).unwrap()[1], 0.8 * force);
    near(frame.member_axial_force(bar).unwrap(), force);
    Ok(())
}

#[test]
fn spatial_frame_transfers_resultants_through_rigid_joints() -> Result<(), FrameError> {
    let mut frame = Frame3::new();
    let base = frame.add_fixed_joint([0.0; 3])?;
    let first = frame.add_joint([2.0, 0.0, 0.0])?;
    let second = frame.add_joint([2.0, 3.0, 0.0])?;
    let tip = frame.add_joint([2.0, 3.0, 1.0])?;
    frame.add_member(base, first, BEAM, [0.0, 0.0, 1.0])?;
    frame.add_member(first, second, BEAM, [0.0, 0.0, 1.0])?;
    frame.add_member(second, tip, BEAM, [1.0, 0.0, 0.0])?;
    frame.set_load(tip, [0.0, 200.0, -300.0, 10.0, 20.0, -40.0])?;
    frame.evaluate()?;
    let reaction = frame.joint_reaction(base).unwrap();
    for (actual, expected) in reaction
        .into_iter()
        .zip([0.0, -200.0, 300.0, 1090.0, -620.0, -360.0])
    {
        near(actual, expected);
    }
    Ok(())
}

#[test]
fn axial_only_frames_preserve_restrained_rotations_and_moment_reactions() -> Result<(), FrameError>
{
    let mut frame = Frame3::new();
    let base = frame.add_fixed_joint([0.0; 3])?;
    let tip = frame.add_pinned_joint([2.0, 0.0, 0.0])?;
    frame.add_bar(base, tip, BEAM.elastic_modulus, BEAM.area)?;
    frame.set_prescribed(
        base,
        [
            Some(0.0),
            Some(0.0),
            Some(0.0),
            Some(0.5),
            Some(0.0),
            Some(0.0),
        ],
    )?;
    frame.set_load(base, [0.0, 0.0, 0.0, 10.0, 0.0, 0.0])?;
    frame.evaluate()?;
    near(frame.joint_displacement(base).unwrap()[3], 0.5);
    near(frame.joint_reaction(base).unwrap()[3], -10.0);
    frame.set_load(tip, [0.0, 0.0, 0.0, 0.0, 20.0, 0.0])?;
    assert_eq!(frame.evaluate(), Err(FrameError::UnsupportedMoment(tip)));
    Ok(())
}
