use nalgebra::{DMatrix, DVector, Matrix3, SMatrix, SVector, Vector3};

use crate::{analysis, finite, positive, FrameError, JointId, MemberId};

/// Global position, in metres.
pub type Point3 = [f64; 3];
/// Force and moment components `[Fx, Fy, Fz, Mx, My, Mz]` in N and N·m.
pub type Load3 = [f64; 6];

type Matrix12 = SMatrix<f64, 12, 12>;
type Vector12 = SVector<f64, 12>;
type Vector6 = SVector<f64, 6>;

/// Properties for a spatial Euler–Bernoulli beam with Saint-Venant torsion.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct BeamProperties3 {
    /// Young's modulus in Pa.
    pub elastic_modulus: f64,
    /// Shear modulus in Pa.
    pub shear_modulus: f64,
    /// Area in m².
    pub area: f64,
    /// Second moment about local y in m⁴.
    pub inertia_y: f64,
    /// Second moment about local z in m⁴.
    pub inertia_z: f64,
    /// Saint-Venant torsion constant in m⁴.
    pub torsion_constant: f64,
}

#[derive(Clone, Debug)]
struct Joint {
    position: Point3,
    axes: Matrix3<f64>,
    prescribed: [Option<f64>; 6],
    load: Load3,
}

#[derive(Clone, Debug)]
struct Member {
    joints: [JointId; 2],
    elastic_modulus: f64,
    area: f64,
    beam: Option<(BeamProperties3, Point3)>,
    release: [[bool; 3]; 2],
    uniform: [f64; 4],
}

#[derive(Clone, Debug)]
struct Results {
    displacement: Vec<Load3>,
    reaction: Vec<Load3>,
    member_forces: Vec<[Load3; 2]>,
}

/// Linear, small-displacement static analysis of spatial frames and trusses.
///
/// Beam and bar members may be mixed in arbitrary connectivity. Joint loads
/// and reported joint results are global. Joint constraints can use skew axes.
#[derive(Clone, Debug, Default)]
pub struct Frame3 {
    joints: Vec<Joint>,
    members: Vec<Member>,
    results: Option<Results>,
}

impl Frame3 {
    pub fn new() -> Self {
        Self::default()
    }

    pub fn add_joint(&mut self, position: Point3) -> Result<JointId, FrameError> {
        self.add_supported(position, [false; 6])
    }

    pub fn add_fixed_joint(&mut self, position: Point3) -> Result<JointId, FrameError> {
        self.add_supported(position, [true; 6])
    }

    pub fn add_pinned_joint(&mut self, position: Point3) -> Result<JointId, FrameError> {
        self.add_supported(position, [true, true, true, false, false, false])
    }

    fn add_supported(&mut self, position: Point3, fixed: [bool; 6]) -> Result<JointId, FrameError> {
        finite(position, "joint position")?;
        let id = JointId(self.joints.len());
        self.joints.push(Joint {
            position,
            axes: Matrix3::identity(),
            prescribed: fixed.map(|fixed| fixed.then_some(0.0)),
            load: [0.0; 6],
        });
        self.results = None;
        Ok(id)
    }

    pub fn joint_count(&self) -> usize {
        self.joints.len()
    }

    pub fn member_count(&self) -> usize {
        self.members.len()
    }

    pub fn joint_position(&self, joint: JointId) -> Option<Point3> {
        self.joints.get(joint.0).map(|joint| joint.position)
    }

    /// Moves a joint after checking all connected member lengths and axes.
    pub fn move_joint(&mut self, joint: JointId, position: Point3) -> Result<(), FrameError> {
        finite(position, "joint position")?;
        self.joint_position(joint)
            .ok_or(FrameError::UnknownJoint(joint))?;
        for member in self
            .members
            .iter()
            .filter(|member| member.joints.contains(&joint))
        {
            let [a, b] = member.joints.map(|id| {
                if id == joint {
                    position
                } else {
                    self.joints[id.0].position
                }
            });
            let (_, x) = direction(a, b)?;
            if let Some((_, z)) = member.beam {
                axes(x, Vector3::from(z))?;
            }
        }
        self.joints[joint.0].position = position;
        self.results = None;
        Ok(())
    }

    /// Sets a right-handed support basis using x and a reference toward z.
    pub fn set_support_axes(
        &mut self,
        joint: JointId,
        x: Point3,
        z_reference: Point3,
    ) -> Result<(), FrameError> {
        let axes = axes(Vector3::from(x), Vector3::from(z_reference))?;
        self.joint_mut(joint)?.axes = axes;
        self.results = None;
        Ok(())
    }

    /// Sets zero restraints in the joint's support axes, in x/y/z/rx/ry/rz order.
    pub fn set_support(&mut self, joint: JointId, fixed: [bool; 6]) -> Result<(), FrameError> {
        self.set_prescribed(joint, fixed.map(|fixed| fixed.then_some(0.0)))
    }

    /// Sets support displacements (m) and rotations (rad). `None` is a free DOF.
    pub fn set_prescribed(
        &mut self,
        joint: JointId,
        values: [Option<f64>; 6],
    ) -> Result<(), FrameError> {
        if values.iter().flatten().any(|value| !value.is_finite()) {
            return Err(FrameError::NonFinite("prescribed displacement"));
        }
        self.joint_mut(joint)?.prescribed = values;
        self.results = None;
        Ok(())
    }

    /// Replaces the joint's globally expressed load.
    pub fn set_load(&mut self, joint: JointId, load: Load3) -> Result<(), FrameError> {
        finite(load, "joint load")?;
        self.joint_mut(joint)?.load = load;
        self.results = None;
        Ok(())
    }

    fn joint_mut(&mut self, id: JointId) -> Result<&mut Joint, FrameError> {
        self.joints
            .get_mut(id.0)
            .ok_or(FrameError::UnknownJoint(id))
    }

    /// Adds a spatial beam. Local x points from start to end, and local z is
    /// the projection of `z_reference` onto the plane perpendicular to x.
    pub fn add_member(
        &mut self,
        start: JointId,
        end: JointId,
        properties: BeamProperties3,
        z_reference: Point3,
    ) -> Result<MemberId, FrameError> {
        for (name, value) in [
            ("shear modulus", properties.shear_modulus),
            ("inertia y", properties.inertia_y),
            ("inertia z", properties.inertia_z),
            ("torsion constant", properties.torsion_constant),
        ] {
            positive(value, name)?;
        }
        self.add_element(
            start,
            end,
            properties.elastic_modulus,
            properties.area,
            Some((properties, z_reference)),
        )
    }

    /// Adds an axial-only, pin-jointed bar.
    pub fn add_bar(
        &mut self,
        start: JointId,
        end: JointId,
        elastic_modulus: f64,
        area: f64,
    ) -> Result<MemberId, FrameError> {
        self.add_element(start, end, elastic_modulus, area, None)
    }

    fn add_element(
        &mut self,
        start: JointId,
        end: JointId,
        elastic_modulus: f64,
        area: f64,
        beam: Option<(BeamProperties3, Point3)>,
    ) -> Result<MemberId, FrameError> {
        positive(elastic_modulus, "elastic modulus")?;
        positive(area, "area")?;
        let a = self
            .joint_position(start)
            .ok_or(FrameError::UnknownJoint(start))?;
        let b = self
            .joint_position(end)
            .ok_or(FrameError::UnknownJoint(end))?;
        let (_, x) = direction(a, b)?;
        if let Some((_, z)) = beam {
            axes(x, Vector3::from(z))?;
        }
        let id = MemberId(self.members.len());
        self.members.push(Member {
            joints: [start, end],
            elastic_modulus,
            area,
            beam,
            release: [[false; 3]; 2],
            uniform: [0.0; 4],
        });
        self.results = None;
        Ok(id)
    }

    /// Sets beam end releases in local `[rx, ry, rz]`, start and end.
    /// Bars already transfer no moments.
    pub fn set_end_releases(
        &mut self,
        member: MemberId,
        released: [[bool; 3]; 2],
    ) -> Result<(), FrameError> {
        self.members
            .get_mut(member.0)
            .ok_or(FrameError::UnknownMember(member))?
            .release = released;
        self.results = None;
        Ok(())
    }

    /// Sets uniform local `[qx, qy, qz, mx]`, in N/m and N·m/m.
    pub fn set_uniform_load(&mut self, member: MemberId, load: [f64; 4]) -> Result<(), FrameError> {
        finite(load, "uniform load")?;
        let member = self
            .members
            .get_mut(member.0)
            .ok_or(FrameError::UnknownMember(member))?;
        if member.beam.is_none() && load[1..].iter().any(|&value| value != 0.0) {
            return Err(FrameError::TransverseBarLoad);
        }
        member.uniform = load;
        self.results = None;
        Ok(())
    }

    pub fn evaluate(&mut self) -> Result<(), FrameError> {
        self.results = None;
        self.results = Some(solve(self)?);
        Ok(())
    }

    /// Global translations in metres and rotations in radians, in x/y/z/rx/ry/rz order.
    pub fn joint_displacement(&self, joint: JointId) -> Option<Load3> {
        self.results.as_ref()?.displacement.get(joint.0).copied()
    }

    /// Global forces and moments from the supports at the joint.
    pub fn joint_reaction(&self, joint: JointId) -> Option<Load3> {
        self.results.as_ref()?.reaction.get(joint.0).copied()
    }

    /// Forces and moments applied to the member in local axes, at start and end.
    pub fn member_end_forces(&self, member: MemberId) -> Option<[Load3; 2]> {
        self.results.as_ref()?.member_forces.get(member.0).copied()
    }

    /// Axial force at midspan in N, positive in tension.
    pub fn member_axial_force(&self, member: MemberId) -> Option<f64> {
        let [start, end] = self.member_end_forces(member)?;
        Some(0.5 * end[0] - 0.5 * start[0])
    }
}

struct Element {
    dofs: [Option<usize>; 12],
    to_local: Matrix12,
    stiffness: Matrix12,
    load: Vector12,
}

impl Element {
    fn new(frame: &Frame3, member: &Member, stride: usize) -> Result<Self, FrameError> {
        let [start, end] = member.joints.map(|id| id.0);
        let (length, x) = direction(frame.joints[start].position, frame.joints[end].position)?;
        let z = match member.beam {
            Some((_, z)) => Vector3::from(z),
            None if x[2].abs() < 0.9 => Vector3::z(),
            None => Vector3::y(),
        };
        let element_axes = axes(x, z)?;
        let mut to_local = Matrix12::zeros();
        for (index, joint) in [start, end].into_iter().enumerate() {
            let transform = element_axes.transpose() * frame.joints[joint].axes;
            to_local
                .fixed_view_mut::<3, 3>(6 * index, 6 * index)
                .copy_from(&transform);
            to_local
                .fixed_view_mut::<3, 3>(6 * index + 3, 6 * index + 3)
                .copy_from(&transform);
        }
        let mut stiffness = Matrix12::zeros();
        let axial = member.elastic_modulus * member.area / length;
        add_pair(&mut stiffness, 0, axial)?;
        let [qx, qy, qz, mx] = member.uniform.map(|load| load * (length / 2.0));
        let my = qz * (length / 6.0);
        let mz = qy * (length / 6.0);
        let mut load =
            Vector12::from_row_slice(&[qx, qy, qz, mx, -my, mz, qx, qy, qz, mx, my, -mz]);
        if let Some((properties, _)) = member.beam {
            add_pair(
                &mut stiffness,
                3,
                properties.shear_modulus * properties.torsion_constant / length,
            )?;
            for (dofs, signs, inertia) in [
                ([1, 5, 7, 11], [1.0; 4], properties.inertia_z),
                ([2, 4, 8, 10], [1.0, -1.0, 1.0, -1.0], properties.inertia_y),
            ] {
                let submatrix =
                    analysis::bending_stiffness(properties.elastic_modulus, inertia, length)?;
                for (i, row) in dofs.into_iter().enumerate() {
                    for (j, column) in dofs.into_iter().enumerate() {
                        stiffness[(row, column)] = submatrix[i][j] * signs[i] * signs[j];
                    }
                }
            }
            if member.release[0][0] && member.release[1][0] {
                if mx != 0.0 {
                    return Err(FrameError::IncompatibleReleaseLoad);
                }
                for dof in [3, 9] {
                    stiffness.row_mut(dof).fill(0.0);
                    stiffness.column_mut(dof).fill(0.0);
                }
            }
            for (end, releases) in member.release.into_iter().enumerate() {
                for (axis, released) in releases.into_iter().enumerate() {
                    if released {
                        condense(&mut stiffness, &mut load, end * 6 + 3 + axis);
                    }
                }
            }
        }

        Ok(Self {
            dofs: std::array::from_fn(|i| {
                let axis = i % 6;
                let joint = if i < 6 { start } else { end };
                (axis < stride).then_some(stride * joint + axis)
            }),
            to_local,
            stiffness,
            load,
        })
    }
}

fn add_pair(matrix: &mut Matrix12, i: usize, stiffness: f64) -> Result<(), FrameError> {
    if !stiffness.is_finite() || stiffness <= 0.0 {
        return Err(FrameError::NumericalRange);
    }
    matrix[(i, i)] = stiffness;
    matrix[(i + 6, i + 6)] = stiffness;
    matrix[(i, i + 6)] = -stiffness;
    matrix[(i + 6, i)] = -stiffness;
    Ok(())
}

fn condense(matrix: &mut Matrix12, load: &mut Vector12, dof: usize) {
    let pivot = matrix[(dof, dof)];
    if pivot != 0.0 {
        let column = matrix.column(dof).into_owned();
        let factors = column / pivot;
        *matrix -= factors * column.transpose();
        *load -= factors * load[dof];
    }
    matrix.row_mut(dof).fill(0.0);
    matrix.column_mut(dof).fill(0.0);
    load[dof] = 0.0;
}

fn solve(frame: &Frame3) -> Result<Results, FrameError> {
    if frame.joints.is_empty() {
        return Err(FrameError::Empty);
    }
    // An axial-only model has no rotational stiffness and needs only the
    // three translational DOFs per joint in its assembled matrix.
    let stride = if frame.members.iter().any(|member| member.beam.is_some()) {
        6
    } else {
        3
    };
    let size = frame.joints.len() * stride;
    let mut stiffness = DMatrix::zeros(size, size);
    let mut loads = DVector::zeros(size);
    let mut moments = Vec::with_capacity(frame.joints.len());
    for (i, joint) in frame.joints.iter().enumerate() {
        let force = joint.axes.transpose() * Vector3::from_row_slice(&joint.load[..3]);
        let moment = joint.axes.transpose() * Vector3::from_row_slice(&joint.load[3..]);
        if moment.iter().any(|value| !value.is_finite()) {
            return Err(FrameError::NumericalRange);
        }
        if stride == 6 {
            loads.fixed_rows_mut::<3>(stride * i + 3).copy_from(&moment);
        } else if (0..3).any(|axis| moment[axis] != 0.0 && joint.prescribed[axis + 3].is_none()) {
            return Err(FrameError::UnsupportedMoment(JointId(i)));
        }
        loads.fixed_rows_mut::<3>(stride * i).copy_from(&force);
        moments.push(moment);
    }
    let elements = frame
        .members
        .iter()
        .map(|member| Element::new(frame, member, stride))
        .collect::<Result<Vec<_>, _>>()?;
    let mut rotational_axes = vec![Matrix3::zeros(); frame.joints.len()];
    for element in &elements {
        // Track which directions actually transfer moment. Scaling this
        // geometric test by beam stiffness could discard weak but active DOFs.
        for end in [0, 6] {
            let joint = element.dofs[end].expect("element has translations") / stride;
            for axis in end + 3..end + 6 {
                if element.stiffness[(axis, axis)] > 0.0 {
                    let direction = element
                        .to_local
                        .fixed_view::<1, 3>(axis, end + 3)
                        .transpose();
                    rotational_axes[joint] += direction * direction.transpose();
                }
            }
        }
        let k = element.to_local.transpose() * element.stiffness * element.to_local;
        let p = element.to_local.transpose() * element.load;
        let active_dofs = element
            .dofs
            .into_iter()
            .enumerate()
            .filter_map(|(local, global)| global.map(|global| (local, global)));
        for (i, row) in active_dofs.clone() {
            loads[row] += p[i];
            for (j, column) in active_dofs.clone() {
                stiffness[(row, column)] += k[(i, j)];
            }
        }
    }
    if stiffness
        .iter()
        .chain(loads.iter())
        .any(|value: &f64| !value.is_finite())
    {
        return Err(FrameError::NumericalRange);
    }

    let mut prescribed = DVector::zeros(size);
    let mut free = Vec::new();
    let mut rotation_changes = Vec::new();
    for (i, joint) in frame.joints.iter().enumerate() {
        let mut rotations = Vec::new();
        for (axis, value) in joint.prescribed.into_iter().take(stride).enumerate() {
            let dof = stride * i + axis;
            match value {
                Some(value) => prescribed[dof] = value,
                None if axis < 3 => free.push(dof),
                None => rotations.push(dof),
            }
        }
        if rotations.is_empty() {
            continue;
        }
        // A local null rotation (e.g. from an oblique hinge or bar-only
        // joint) transfers no actions, so leave it out of the global solve.
        let block = DMatrix::from_fn(rotations.len(), rotations.len(), |r, c| {
            rotational_axes[i][(rotations[r] % 6 - 3, rotations[c] % 6 - 3)]
        });
        let scale = block.amax();
        if scale == 0.0 {
            if rotations.iter().any(|&dof| loads[dof] != 0.0) {
                return Err(FrameError::UnsupportedMoment(JointId(i)));
            }
            continue;
        }
        let eig = (block / scale).symmetric_eigen();
        if eig.eigenvalues.iter().all(|&value| value > 1e-12) {
            free.extend(rotations);
            continue;
        }
        let moment =
            DVector::from_iterator(rotations.len(), rotations.iter().map(|&dof| loads[dof]));
        let modal_moment = eig.eigenvectors.transpose() * &moment;
        for (j, &value) in eig.eigenvalues.iter().enumerate() {
            if value > 1e-12 {
                free.push(rotations[j]);
            } else if modal_moment[j].abs() > 1e-12 * moment.amax() {
                return Err(FrameError::UnsupportedMoment(JointId(i)));
            }
        }
        rotation_changes.push((rotations, eig.eigenvectors));
    }

    let effective = &loads - &stiffness * &prescribed;
    let displacement = if rotation_changes.is_empty() {
        prescribed + analysis::solve_free(&stiffness, &effective, &free)?
    } else {
        let mut basis = DMatrix::identity(size, size);
        for (indices, vectors) in rotation_changes {
            for (i, &row) in indices.iter().enumerate() {
                for (j, &column) in indices.iter().enumerate() {
                    basis[(row, column)] = vectors[(i, j)];
                }
            }
        }
        let transpose = basis.transpose();
        let correction = analysis::solve_free(
            &(&transpose * &stiffness * &basis),
            &(transpose * effective),
            &free,
        )?;
        prescribed + basis * correction
    };
    let residual = stiffness * &displacement - loads;
    if residual
        .iter()
        .chain(displacement.iter())
        .any(|value| !value.is_finite())
    {
        return Err(FrameError::NumericalRange);
    }
    let mut results = Results {
        displacement: Vec::with_capacity(frame.joints.len()),
        reaction: Vec::with_capacity(frame.joints.len()),
        member_forces: Vec::with_capacity(elements.len()),
    };
    for (i, joint) in frame.joints.iter().enumerate() {
        let u = Vector6::from_fn(|axis, _| {
            if axis < stride {
                displacement[stride * i + axis]
            } else {
                joint.prescribed[axis].unwrap_or(0.0)
            }
        });
        let r = Vector6::from_fn(|axis, _| {
            if joint.prescribed[axis].is_none() {
                0.0
            } else if axis < stride {
                residual[stride * i + axis]
            } else {
                -moments[i][axis - 3]
            }
        });
        results.displacement.push(to_global(joint, u));
        results.reaction.push(to_global(joint, r));
    }
    for element in elements {
        let u = Vector12::from_fn(|i, _| element.dofs[i].map_or(0.0, |dof| displacement[dof]));
        let f = element.stiffness * (element.to_local * u) - element.load;
        if f.iter().any(|value| !value.is_finite()) {
            return Err(FrameError::NumericalRange);
        }
        results.member_forces.push(std::array::from_fn(|end| {
            std::array::from_fn(|i| f[6 * end + i])
        }));
    }
    Ok(results)
}

fn to_global(joint: &Joint, value: Vector6) -> Load3 {
    let linear = joint.axes * value.fixed_rows::<3>(0);
    let angular = joint.axes * value.fixed_rows::<3>(3);
    [
        linear[0], linear[1], linear[2], angular[0], angular[1], angular[2],
    ]
}

fn direction(a: Point3, b: Point3) -> Result<(f64, Vector3<f64>), FrameError> {
    let d = Vector3::from(b) - Vector3::from(a);
    let length = d[0].hypot(d[1]).hypot(d[2]);
    if !length.is_finite() || length == 0.0 {
        return Err(FrameError::InvalidLength);
    }
    Ok((length, d / length))
}

/// Columns express local axes in the global basis.
fn axes(x: Vector3<f64>, z_reference: Vector3<f64>) -> Result<Matrix3<f64>, FrameError> {
    fn unit(v: Vector3<f64>) -> Result<Vector3<f64>, FrameError> {
        let length = v[0].hypot(v[1]).hypot(v[2]);
        if !length.is_finite() || length == 0.0 {
            return Err(FrameError::InvalidAxes);
        }
        Ok(v / length)
    }
    let x = unit(x)?;
    let cross = unit(z_reference)?.cross(&x);
    if cross.norm_squared() <= 1e-24 {
        return Err(FrameError::InvalidAxes);
    }
    let y = unit(cross)?;
    let z = x.cross(&y);
    Ok(Matrix3::from_columns(&[x, y, z]))
}
