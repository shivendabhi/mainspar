//! Lift, induced drag, and moment of the wing and tail, from Zephyr.
//!
//! Zephyr works on plain numbers and returns the gradient of a load with respect
//! to each mesh node. This module carries those gradients into [`Scalar`], so that
//! the loads depend on the design like any other number.

use zephyr_vlm::core::Vec3;
use zephyr_vlm::geometry::{MeshInput, SurfaceMesh};
use zephyr_vlm::gradients::{StripLoadAdjoint, StripLoadCotangent};
use zephyr_vlm::solver::{FlightCondition, VortexLatticeSolver};

use crate::Scalar;
use crate::aero::AeroError;

/// Mesh nodes of the right half of a surface, in rows from leading to trailing
/// edge. Each row runs from root to tip. The left half mirrors it.
#[derive(Debug, Clone)]
pub(super) struct Sheet<T> {
    pub rows: Vec<Vec<[T; 3]>>,
    /// Cosine and sine of the angle by which each half rises towards its tip.
    pub dihedral: [T; 2],
}

/// The mesh stops this part of a strip before each tip. Hough ("Remarks on
/// Vortex-Lattice Methods", Journal of Aircraft, 1973) shows that a lattice then
/// gives the right lift and induced drag with few strips.
pub(super) const TIP_INSET: f64 = 0.25;

/// Panels along the chord and along the half span of each surface. A wing needs at least two along
/// the chord to have the moment of its airfoil.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Grid {
    pub wing: [usize; 2],
    pub tail: [usize; 2],
}

impl Grid {
    /// 256 panels.
    pub const FINE: Self = Self {
        wing: [8, 12],
        tail: [4, 8],
    };
    /// 84 panels. Lift and induced drag stay within 1% of [`Self::FINE`].
    pub const COARSE: Self = Self {
        wing: [4, 8],
        tail: [2, 5],
    };
}

/// One strip on the right half, from leading to trailing edge.
#[derive(Debug, Clone, Copy)]
pub(super) struct Strip<T> {
    pub sheet: usize,
    pub dihedral: [T; 2],
    pub chord: T,
    pub area: T,
    /// Force divided by dynamic pressure.
    pub force: Vec3,
}

impl<T: Scalar> Strip<T> {
    /// Lift of the strip divided by dynamic pressure, for the lift direction `up` of
    /// the whole aircraft.
    pub fn lift(&self, up: &Direction<T>) -> T {
        let [x, y, z] = self.normal(up);
        x * self.force.x + y * self.force.y + z * self.force.z
    }

    /// The direction of [`Self::lift`], without gradients.
    pub fn across(&self, up: &Direction<T>) -> Vec3 {
        Vec3::from(self.normal(up).map(|x| x.re()))
    }

    /// Across the air and the span of the strip.
    fn normal(&self, up: &Direction<T>) -> [T; 3] {
        let [cos, sin] = self.dihedral;
        [up.x * cos, -up.z * sin, up.z * cos]
    }
}

/// A direction in the plane of symmetry. x points back and z up.
#[derive(Debug, Clone, Copy)]
pub(super) struct Direction<T> {
    pub x: T,
    pub z: T,
}

impl<T: Scalar> Direction<T> {
    /// Part of a force in this direction.
    pub fn dot(&self, force: &Vec3) -> T {
        self.x * force.x + self.z * force.z
    }

    /// The direction without gradients.
    pub fn plain(&self) -> Vec3 {
        Vec3::new(self.x.re(), 0.0, self.z.re())
    }
}

/// Where lift points at an angle of attack in radians.
pub(super) fn lift_direction<T: Scalar>(angle: T) -> Direction<T> {
    Direction {
        x: -angle.sin(),
        z: angle.cos(),
    }
}

/// Where drag points at an angle of attack in radians.
pub(super) fn drag_direction<T: Scalar>(angle: T) -> Direction<T> {
    Direction {
        x: angle.cos(),
        z: angle.sin(),
    }
}

/// The flow at one angle of attack.
pub(super) struct Flow<'a, T> {
    lattice: &'a Lattice<T>,
    condition: FlightCondition,
    /// Force on each strip and its moment about the nose, on both halves.
    loads: (Vec<Vec3>, Vec<Vec3>),
}

/// A weighted sum of strip forces and moments. The weights are constant.
#[derive(Debug, Clone)]
pub(super) struct Weights(StripLoadCotangent);

/// How a weighted sum changes.
#[derive(Debug, Clone, Copy)]
pub(super) struct Change<T> {
    /// With the shape. The real part is zero.
    pub shape: T,
    /// With the angle of attack, per radian.
    pub per_angle: f64,
}

impl<T: Scalar> Change<T> {
    /// The whole change, where the real part of `angle` is the angle that was solved.
    /// Its real part is zero.
    pub fn at(&self, angle: T) -> T {
        self.shape + (angle - angle.re()) * self.per_angle
    }
}

pub(super) struct Lattice<T> {
    sheets: Vec<Sheet<T>>,
    mesh: MeshInput,
    solver: VortexLatticeSolver,
}

impl<T: Scalar> Lattice<T> {
    pub fn new(sheets: Vec<Sheet<T>>) -> Result<Self, AeroError> {
        let mut mesh = MeshInput::default();
        for (index, sheet) in sheets.iter().enumerate() {
            let mut surface = SurfaceMesh::new(
                format!("surface {index}"),
                sheet.rows.len() - 1,
                sheet.rows[0].len() - 1,
            );
            surface.y_duplicated = true;
            surface.nodes = sheet
                .rows
                .iter()
                .flatten()
                .map(|node| Vec3::new(node[0].re(), node[1].re(), node[2].re()))
                .collect();
            mesh.surfaces.push(surface);
        }
        let mut solver = VortexLatticeSolver::new();
        solver.set_mesh(&mesh).map_err(AeroError::lattice)?;
        Ok(Self {
            sheets,
            mesh,
            solver,
        })
    }

    /// Solves at an angle of attack in radians.
    pub fn solve(&mut self, angle: f64) -> Result<Flow<'_, T>, AeroError> {
        let condition = FlightCondition {
            alpha: angle,
            ..FlightCondition::default()
        };
        self.solver.solve(&condition).map_err(AeroError::lattice)?;
        let loads = self.adjoint(&condition)?.strip_loads();
        Ok(Flow {
            lattice: self,
            condition,
            loads,
        })
    }

    fn adjoint<'a>(
        &'a self,
        condition: &'a FlightCondition,
    ) -> Result<StripLoadAdjoint<'a>, AeroError> {
        let nose = vec![Vec3::zeros(); self.solver.mesh().strip_count()];
        StripLoadAdjoint::new(&self.solver, condition, &nose).map_err(AeroError::lattice)
    }
}

impl<T: Scalar> Flow<'_, T> {
    /// Strips on the right half, by surface and then from root to tip.
    pub fn strips(&self) -> Vec<Strip<T>> {
        let mut strips = Vec::new();
        let mut first = 0;
        for (index, sheet) in self.lattice.sheets.iter().enumerate() {
            let (front, rear) = (&sheet.rows[0], &sheet.rows[sheet.rows.len() - 1]);
            let count = front.len() - 1;
            for j in 0..count {
                // The last strip also stands for the tip that the mesh leaves out.
                let width = if j + 1 == count { 1.0 + TIP_INSET } else { 1.0 };
                let chord = (rear[j][0] - front[j][0] + rear[j + 1][0] - front[j + 1][0]) * 0.5;
                strips.push(Strip {
                    sheet: index,
                    dihedral: sheet.dihedral,
                    chord,
                    area: chord * (front[j + 1][1] - front[j][1]) / sheet.dihedral[0] * width,
                    force: self.loads.0[first + j],
                });
            }
            // The mirrored strips follow.
            first += 2 * count;
        }
        strips
    }

    /// Weights for the strips that [`Self::strips`] lists. Each also stands for
    /// its mirror image.
    pub fn strip_weights(&self, weights: &[Vec3]) -> Weights {
        let mut all = StripLoadCotangent::zeros(self.loads.0.len());
        let (mut first, mut taken) = (0, 0);
        for sheet in &self.lattice.sheets {
            let count = sheet.rows[0].len() - 1;
            for (j, weight) in weights[taken..taken + count].iter().enumerate() {
                all.force[first + j] = *weight * 2.0;
            }
            taken += count;
            first += 2 * count;
        }
        Weights(all)
    }

    /// Weights for the part of the total force in a direction.
    pub fn force_weights(&self, direction: &Direction<T>) -> Weights {
        self.total_weights(direction.plain(), Vec3::zeros())
    }

    /// Weights for the total nose-up moment about the nose.
    pub fn moment_weights(&self) -> Weights {
        self.total_weights(Vec3::zeros(), Vec3::y())
    }

    /// The same weights on every strip of both halves.
    fn total_weights(&self, force: Vec3, moment: Vec3) -> Weights {
        let count = self.loads.0.len();
        Weights(StripLoadCotangent {
            force: vec![force; count],
            moment: vec![moment; count],
        })
    }

    /// Total force and moment about the nose, divided by dynamic pressure.
    pub fn totals(&self) -> (Vec3, Vec3) {
        (self.loads.0.iter().sum(), self.loads.1.iter().sum())
    }

    /// How each weighted sum changes with the shape and the angle of attack. Zephyr
    /// gives the gradient with respect to each mesh node, and this chains it to the
    /// gradients of the nodes.
    pub fn changes<const N: usize>(
        &self,
        weights: [Weights; N],
    ) -> Result<[Change<T>; N], AeroError> {
        let columns = weights.map(|Weights(column)| column);
        let adjoint = self.lattice.adjoint(&self.condition)?;
        let nodes = adjoint
            .mesh_node_cotangents(&self.lattice.mesh, &columns)
            .map_err(AeroError::lattice)?;
        let angles = adjoint
            .flight_condition_cotangents(&columns)
            .map_err(AeroError::lattice)?;
        Ok(std::array::from_fn(|column| {
            let mut shape = T::from(0.0);
            let surfaces = nodes[column].surfaces.iter().zip(&self.lattice.sheets);
            for (gradients, sheet) in surfaces {
                for (gradient, node) in gradients.iter().zip(sheet.rows.iter().flatten()) {
                    for (slope, x) in gradient.iter().zip(node) {
                        shape += (*x - x.re()) * *slope;
                    }
                }
            }
            Change {
                shape,
                per_angle: angles[column].by_alpha,
            }
        }))
    }
}
