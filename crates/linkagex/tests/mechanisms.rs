use linkagex::{LinkageError, Mechanism, Motion};

fn near(actual: f64, expected: f64) {
    assert!(
        (actual - expected).abs() < 1e-8,
        "expected {expected}, got {actual}"
    );
}

#[test]
fn spatial_multiloop_constraints_close_and_track_the_driven_assembly() -> Result<(), LinkageError> {
    let mut mechanism = Mechanism::new();
    let a = mechanism.add_joint([0.0, 0.0, 0.0], Motion::Fixed)?;
    let b = mechanism.add_joint([4.0, 0.0, 0.0], Motion::Fixed)?;
    let c = mechanism.add_joint([0.0, 4.0, 0.0], Motion::Fixed)?;
    let d = mechanism.add_joint([1.2, 0.8, 1.7], Motion::Free)?;
    let e = mechanism.add_joint([1.9, 1.2, 3.1], Motion::Free)?;
    let links = [
        (a, d, 6.0_f64),
        (b, d, 14.0),
        (c, d, 14.0),
        (a, e, 14.0),
        (b, e, 14.0),
        (d, e, 2.0),
    ];
    for (start, end, length_squared) in links {
        mechanism.add_link(start, end, length_squared.sqrt())?;
    }
    let start = mechanism.solve()?;
    for (actual, expected) in start
        .joint_position(d)
        .unwrap()
        .into_iter()
        .zip([1.0, 1.0, 2.0])
    {
        near(actual, expected);
    }
    for (actual, expected) in start
        .joint_position(e)
        .unwrap()
        .into_iter()
        .zip([2.0, 1.0, 3.0])
    {
        near(actual, expected);
    }

    mechanism.set_reference(b, [4.2, 0.0, 0.0])?;
    let moved = mechanism.solve_from(&start)?;
    near(moved.joint_position(e).unwrap()[0], 2.1);
    assert!(moved.joint_position(d).unwrap()[2] > 0.0);
    for (a, b, length_squared) in links {
        let a = moved.joint_position(a).unwrap();
        let b = moved.joint_position(b).unwrap();
        near(
            a.into_iter().zip(b).map(|(a, b)| (a - b).powi(2)).sum(),
            length_squared,
        );
    }
    Ok(())
}

#[test]
fn planar_slider_and_unconstrained_motion_are_distinguished() -> Result<(), LinkageError> {
    let mut mechanism = Mechanism::new();
    let driver = mechanism.add_joint([0.0, 1.0, 0.0], Motion::Fixed)?;
    let slider = mechanism.add_joint([3.0, 0.0, 0.0], Motion::Slider([1.0, 0.0, 0.0]))?;
    mechanism.add_link(driver, slider, 2.0)?;
    let pose = mechanism.solve()?;
    near(pose.joint_position(slider).unwrap()[0], 3.0_f64.sqrt());
    mechanism.set_reference(driver, [0.6, 0.8, 0.0])?;
    let pose = mechanism.solve_from(&pose)?;
    near(
        pose.joint_position(slider).unwrap()[0],
        0.6 + 3.36_f64.sqrt(),
    );

    let free = mechanism.add_joint([0.0, 2.0, 0.0], Motion::Free)?;
    mechanism.add_link(slider, free, 2.0)?;
    assert!(matches!(
        mechanism.solve(),
        Err(LinkageError::Underconstrained)
    ));
    Ok(())
}
