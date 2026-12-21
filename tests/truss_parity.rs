use engx::{framex, trussx};

fn near(actual: f64, expected: f64) {
    assert!(
        (actual - expected).abs() <= 1e-10 * expected.abs().max(1.0),
        "expected {expected}, got {actual}"
    );
}

#[test]
fn planar_trusses_match_with_explicit_supports_and_combined_nodal_loads(
) -> Result<(), Box<dyn std::error::Error>> {
    let points = [[0.0, 0.0], [5.0, 0.0], [1.5, 2.0], [3.5, 2.0]];
    let supports = [[true, true], [false, true], [false, false], [false, false]];
    let loads = [
        [0.0, 0.0],
        [350.0, 0.0],
        [800.0, -2_000.0],
        [-150.0, -1_100.0],
    ];
    let members = [(0, 1), (0, 2), (2, 3), (3, 1), (2, 1)];
    for swap_axes in [false, true] {
        let orient = |[x, y]: [f64; 2]| if swap_axes { [y, x] } else { [x, y] };
        let mut frame = framex::Frame::new();
        let mut truss = trussx::Truss::new();
        truss.set_gravity([0.0; 3])?;
        let mut joints = Vec::new();
        for ((position, support), load) in points.into_iter().zip(supports).zip(loads) {
            let [x, y] = orient(position);
            let [fx, fy] = orient(load);
            let [fix_x, fix_y] = if swap_axes {
                [support[1], support[0]]
            } else {
                support
            };
            let frame_joint = frame.add_joint(framex::point(x, y))?;
            frame.set_support(
                frame_joint,
                framex::Support {
                    x: fix_x,
                    y: fix_y,
                    rotation: false,
                },
            )?;
            frame.set_load(frame_joint, framex::load(fx, fy, 0.0))?;
            let truss_joint = truss.add_joint(trussx::point(x, y, 0.0));
            truss.set_support(truss_joint, [fix_x, fix_y, true])?;
            truss.set_load(truss_joint, trussx::force(fx, fy, 0.0))?;
            joints.push((frame_joint, truss_joint));
        }

        let mut bars = Vec::new();
        for (index, (start, end)) in members.into_iter().enumerate() {
            let area = 0.005 + index as f64 * 0.001;
            let modulus = 200e9;
            let bar = frame.add_bar(joints[start].0, joints[end].0, modulus, area)?;
            let member = truss.add_member(joints[start].1, joints[end].1);
            truss.set_member_properties(member, area, modulus)?;
            bars.push((bar, member));
        }
        frame.evaluate()?;
        truss.evaluate()?;

        for (frame_joint, truss_joint) in joints {
            let [x, y, rotation] = frame.joint_displacement(frame_joint).unwrap();
            let displacement = truss.joint_displacement(truss_joint).unwrap();
            near(x, displacement.x);
            near(y, displacement.y);
            near(rotation, 0.0);
            let [fx, fy, moment] = frame.joint_reaction(frame_joint).unwrap();
            let reaction = truss.joint_reaction(truss_joint).unwrap();
            near(fx, reaction.x);
            near(fy, reaction.y);
            near(moment, 0.0);
        }
        for (bar, member) in bars {
            near(
                frame.member_axial_force(bar).unwrap(),
                truss.member_axial_force(member).unwrap(),
            );
        }
    }
    Ok(())
}
