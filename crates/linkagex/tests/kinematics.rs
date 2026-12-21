use linkagex::{Assembly, FourBar, LinkageError};
use std::f64::consts::{FRAC_PI_2, PI};

fn near(actual: f64, expected: f64) {
    assert!(
        (actual - expected).abs() < 1e-10,
        "expected {expected}, got {actual}"
    );
}

#[test]
fn both_assembly_branches_close_and_parallelogram_matches_input() -> Result<(), LinkageError> {
    let linkage = FourBar::new(3.0, 1.0, 3.0, 1.0)?;
    let left = linkage.solve(FRAC_PI_2, Assembly::Left)?;
    let right = linkage.solve(FRAC_PI_2, Assembly::Right)?;
    near(left.rocker_angle, FRAC_PI_2);
    near(left.transmission_angle, FRAC_PI_2);
    for pose in [left, right] {
        let [x, y] = pose.rocker_tip;
        near((x - 3.0).hypot(y), 1.0);
        near(x.hypot(y - 1.0), 3.0);
    }
    assert!(left.rocker_tip[0] + 3.0 * (left.rocker_tip[1] - 1.0) > 0.0);
    assert!(right.rocker_tip[0] + 3.0 * (right.rocker_tip[1] - 1.0) < 0.0);
    Ok(())
}

#[test]
fn sweep_retains_tangent_and_unreachable_samples() -> Result<(), LinkageError> {
    let linkage = FourBar::new(3.0, 1.0, 1.0, 1.0)?;
    let left = linkage.solve(0.0, Assembly::Left)?;
    let right = linkage.solve(0.0, Assembly::Right)?;
    assert_eq!(left.rocker_tip, [2.0, 0.0]);
    assert_eq!(left.rocker_tip, right.rocker_tip);
    near(left.transmission_angle, 0.0);
    let angles = [0.0, PI, f64::NAN, 0.0];
    let results: Vec<_> = linkage.sweep(&angles, Assembly::Left).collect();
    assert_eq!(
        results,
        [
            Ok(left),
            Err(LinkageError::Unreachable),
            Err(LinkageError::InvalidAngle),
            Ok(left)
        ]
    );
    Ok(())
}

#[test]
fn coincident_circles_distinguish_indeterminate_from_impossible() -> Result<(), LinkageError> {
    assert_eq!(
        FourBar::new(1.0, 1.0, 2.0, 2.0)?.solve(0.0, Assembly::Left),
        Err(LinkageError::Indeterminate),
    );
    assert_eq!(
        FourBar::new(1.0, 1.0, 2.0, 1.0)?.solve(0.0, Assembly::Left),
        Err(LinkageError::Unreachable),
    );
    Ok(())
}
