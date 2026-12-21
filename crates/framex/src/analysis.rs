//! Direct stiffness assembly and element force recovery.

use nalgebra::{DMatrix, DVector, SMatrix, SVector};

use crate::{geometry, Frame, FrameError, JointId, Member, Results};

type Matrix6 = SMatrix<f64, 6, 6>;
type Vector6 = SVector<f64, 6>;

struct Element {
    dofs: [usize; 6],
    to_local: Matrix6,
    stiffness: Matrix6,
    load: Vector6,
}

impl Element {
    fn new(frame: &Frame, member: &Member) -> Result<Self, FrameError> {
        let [start, end] = member.joints.map(|id| id.0);
        let (length, c, s) = geometry(frame.joints[start].position, frame.joints[end].position)?;
        let to_local = Matrix6::from_row_slice(&[
            c, s, 0.0, 0.0, 0.0, 0.0, -s, c, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 0.0,
            0.0, 0.0, c, s, 0.0, 0.0, 0.0, 0.0, -s, c, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 1.0,
        ]);
        let mut stiffness = Matrix6::zeros();
        let axial = member.elastic_modulus * member.area / length;
        if !axial.is_finite() || axial <= 0.0 {
            return Err(FrameError::NumericalRange);
        }
        stiffness[(0, 0)] = axial;
        stiffness[(3, 3)] = axial;
        stiffness[(0, 3)] = -axial;
        stiffness[(3, 0)] = -axial;
        if let Some(inertia) = member.inertia {
            let bending = bending_stiffness(member.elastic_modulus, inertia, length)?;
            let indices = [1, 2, 4, 5];
            for (i, row) in indices.into_iter().enumerate() {
                for (j, column) in indices.into_iter().enumerate() {
                    stiffness[(row, column)] = bending[i][j];
                }
            }
        }
        let [qx, qy] = member.uniform_load;
        let axial_load = qx * (length / 2.0);
        let transverse_load = qy * (length / 2.0);
        let moment = transverse_load * (length / 6.0);
        let load = Vector6::new(
            axial_load,
            transverse_load,
            moment,
            axial_load,
            transverse_load,
            -moment,
        );
        Ok(Self {
            dofs: [
                3 * start,
                3 * start + 1,
                3 * start + 2,
                3 * end,
                3 * end + 1,
                3 * end + 2,
            ],
            to_local,
            stiffness,
            load,
        })
    }
}

pub(super) fn solve(frame: &Frame) -> Result<Results, FrameError> {
    if frame.joints.is_empty() {
        return Err(FrameError::Empty);
    }
    let dofs = 3 * frame.joints.len();
    let mut stiffness = DMatrix::zeros(dofs, dofs);
    let mut load = DVector::from_iterator(dofs, frame.joints.iter().flat_map(|joint| joint.load));
    let mut has_beam = vec![false; frame.joints.len()];
    let mut elements = Vec::with_capacity(frame.members.len());
    for member in &frame.members {
        let element = Element::new(frame, member)?;
        let to_global = element.to_local.transpose();
        let global_stiffness = to_global * element.stiffness * element.to_local;
        let global_load = to_global * element.load;
        for (i, row) in element.dofs.into_iter().enumerate() {
            load[row] += global_load[i];
            for (j, column) in element.dofs.into_iter().enumerate() {
                stiffness[(row, column)] += global_stiffness[(i, j)];
            }
        }
        if member.inertia.is_some() {
            for joint in member.joints {
                has_beam[joint.0] = true;
            }
        }
        elements.push(element);
    }
    if stiffness
        .iter()
        .chain(load.iter())
        .any(|value: &f64| !value.is_finite())
    {
        return Err(FrameError::NumericalRange);
    }

    let mut free = Vec::new();
    for (i, joint) in frame.joints.iter().enumerate() {
        for (axis, restrained) in joint.support.restraints().into_iter().enumerate() {
            if !restrained {
                if axis == 2 && !has_beam[i] {
                    if joint.load[2] != 0.0 {
                        return Err(FrameError::UnsupportedMoment(JointId(i)));
                    }
                } else {
                    free.push(3 * i + axis);
                }
            }
        }
    }

    let displacement = solve_free(&stiffness, &load, &free)?;
    let residual = stiffness * &displacement - load;
    let displacements = displacement
        .as_slice()
        .chunks_exact(3)
        .map(|v| [v[0], v[1], v[2]])
        .collect();
    let reactions = residual
        .as_slice()
        .chunks_exact(3)
        .zip(&frame.joints)
        .map(|(r, joint)| {
            let fixed = joint.support.restraints();
            std::array::from_fn(|i| if fixed[i] { r[i] } else { 0.0 })
        })
        .collect();
    let mut member_end_forces = Vec::with_capacity(elements.len());
    for element in elements {
        let global_displacement = Vector6::from_fn(|i, _| displacement[element.dofs[i]]);
        let local_displacement = element.to_local * global_displacement;
        let force = element.stiffness * local_displacement - element.load;
        if force.iter().any(|value| !value.is_finite()) {
            return Err(FrameError::NumericalRange);
        }
        member_end_forces.push([
            [force[0], force[1], force[2]],
            [force[3], force[4], force[5]],
        ]);
    }
    if residual.iter().any(|value| !value.is_finite()) {
        return Err(FrameError::NumericalRange);
    }
    Ok(Results {
        displacements,
        reactions,
        member_end_forces,
    })
}

pub(crate) fn solve_free(
    stiffness: &DMatrix<f64>,
    load: &DVector<f64>,
    free: &[usize],
) -> Result<DVector<f64>, FrameError> {
    let mut displacement = DVector::zeros(load.len());
    if free.is_empty() {
        return Ok(displacement);
    }
    // Scale translation and rotation DOFs before testing for a mechanism.
    let mut scale = Vec::with_capacity(free.len());
    for &dof in free {
        let diagonal = stiffness[(dof, dof)];
        if diagonal <= 0.0 {
            return Err(FrameError::Unstable);
        }
        scale.push(diagonal.sqrt().recip());
    }
    let matrix = DMatrix::from_fn(free.len(), free.len(), |i, j| {
        stiffness[(free[i], free[j])] * scale[i] * scale[j]
    });
    let rhs = DVector::from_fn(free.len(), |i, _| load[free[i]] * scale[i]);
    if matrix
        .iter()
        .chain(rhs.iter())
        .any(|value| !value.is_finite())
    {
        return Err(FrameError::NumericalRange);
    }
    let factor = matrix.cholesky().ok_or(FrameError::Unstable)?;
    // Rotation of a member with very different axial and bending stiffness
    // can leave roundoff at a true zero pivot even after diagonal scaling.
    let pivot_tolerance = 1e-12_f64.max(f64::EPSILON * free.len() as f64);
    if factor
        .l_dirty()
        .diagonal()
        .iter()
        .any(|p| p * p <= pivot_tolerance)
    {
        return Err(FrameError::Unstable);
    }
    let solution = factor.solve(&rhs);
    for (i, &dof) in free.iter().enumerate() {
        displacement[dof] = scale[i] * solution[i];
    }
    if displacement.iter().any(|value| !value.is_finite()) {
        return Err(FrameError::NumericalRange);
    }
    Ok(displacement)
}

pub(crate) fn bending_stiffness(
    e: f64,
    inertia: f64,
    length: f64,
) -> Result<[[f64; 4]; 4], FrameError> {
    let ei_over_l = e * inertia / length;
    let shear_rotation = 6.0 * ei_over_l / length;
    let shear = 2.0 * shear_rotation / length;
    let rotation = 4.0 * ei_over_l;
    let rotation_cross = 2.0 * ei_over_l;
    if [shear, shear_rotation, rotation, rotation_cross]
        .iter()
        .any(|v| !v.is_finite() || *v <= 0.0)
    {
        return Err(FrameError::NumericalRange);
    }
    Ok([
        [shear, shear_rotation, -shear, shear_rotation],
        [shear_rotation, rotation, -shear_rotation, rotation_cross],
        [-shear, -shear_rotation, shear, -shear_rotation],
        [shear_rotation, rotation_cross, -shear_rotation, rotation],
    ])
}
