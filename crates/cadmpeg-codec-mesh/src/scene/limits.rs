// SPDX-License-Identifier: Apache-2.0
//! The tessellation limits of one body.

use cadmpeg_ir::geometry::SolvedSurfaceGeometry;
use cadmpeg_ir::index::{ModelIndex, StandardIndex};
use cadmpeg_ir::math::Point3;
use cadmpeg_ir::topology::Body;

/// Mesh chord as a share of a body's curved-face box diagonal.
const CHORD_RATIO: f64 = 2e-3;
/// Smallest mesh chord, in model tolerances.
const MIN_CHORD_TOLERANCES: f64 = 10.0;
/// Largest normal turn across one mesh triangle, in radians.
const MESH_ANGLE: f64 = 0.3;
/// Largest vertex count of one face mesh. Angle refinement cannot converge
/// across a singular parametrization, so the cap bounds that grind.
const MESH_MAX_VERTICES: usize = 4096;

/// Expands `grow` by the axis-aligned box of an untrimmed analytic sphere or
/// the control net of a NURBS face. A complete sphere has no vertices.
fn grow_carrier(geometry: &SolvedSurfaceGeometry, grow: &mut impl FnMut(Point3)) {
    match geometry {
        SolvedSurfaceGeometry::Nurbs(nurbs) => {
            for pole in nurbs.poles() {
                grow(pole.get());
            }
        }
        SolvedSurfaceGeometry::Sphere(sphere) => {
            let center = sphere.center().get();
            let radius = sphere.radius().get().abs();
            grow(Point3::new(
                center.x - radius,
                center.y - radius,
                center.z - radius,
            ));
            grow(Point3::new(
                center.x + radius,
                center.y + radius,
                center.z + radius,
            ));
        }
        _ => {}
    }
}

/// An axis-aligned box grown point by point.
struct Extent {
    low: [f64; 3],
    high: [f64; 3],
}

impl Extent {
    const EMPTY: Self = Self {
        low: [f64::INFINITY; 3],
        high: [f64::NEG_INFINITY; 3],
    };

    fn grow(&mut self, position: Point3) {
        for (axis, value) in [position.x, position.y, position.z].into_iter().enumerate() {
            self.low[axis] = self.low[axis].min(value);
            self.high[axis] = self.high[axis].max(value);
        }
    }

    /// The diagonal of a box with a positive finite extent.
    fn diagonal(&self) -> Option<f64> {
        let diagonal = (0..3)
            .map(|axis| (self.high[axis] - self.low[axis]).powi(2))
            .sum::<f64>()
            .sqrt();
        (diagonal.is_finite() && diagonal > 0.0).then_some(diagonal)
    }
}

/// The tessellation limits of `body`: a chord of a fixed share of the
/// vertex-and-carrier box diagonal of its curved faces, the angle
/// [`MESH_ANGLE`], and pcurves to half the model tolerance. A plane meshes
/// exactly at any chord, so planar faces size the chord only for a body with
/// no curved face. `chord` and `angle` replace the derived values.
pub(super) fn body_options(
    index: &ModelIndex<'_>,
    body: &Body,
    chord: Option<f64>,
    angle: Option<f64>,
) -> cadmpeg_tessellate::Options {
    let query = StandardIndex;
    let mut curved = Extent::EMPTY;
    let mut planar = Extent::EMPTY;
    let geometry = &index.ir().geometry;
    let faces = geometry
        .stated_body_regions(&body.id)
        .flat_map(cadmpeg_ir::topology::Region::stated_shells)
        .flat_map(|shell| geometry.stated_shell_faces(shell));
    for face in faces {
        let carrier = index
            .surfaces(face.surface.as_str(), query)
            .and_then(|surface| surface.geometry.solved());
        let extent = if matches!(carrier, Some(SolvedSurfaceGeometry::Plane(_))) {
            &mut planar
        } else {
            &mut curved
        };
        let mut grow = |position| extent.grow(position);
        if let Some(geometry) = carrier {
            grow_carrier(geometry, &mut grow);
        }
        let edges = face
            .loops
            .stated()
            .filter_map(|loop_id| index.loops(loop_id.as_str(), query))
            .flat_map(|loop_| loop_.coedges().iter())
            .filter_map(|coedge| index.coedges(coedge.as_str(), query))
            .filter_map(|coedge| index.edges(coedge.edge.as_str(), query));
        for vertex in edges.flat_map(cadmpeg_ir::topology::Edge::vertices) {
            if let Some(point) = index
                .vertices(vertex.as_str(), query)
                .and_then(|vertex| index.points(vertex.point.as_str(), query))
            {
                grow(point.position().get());
            }
        }
    }
    let tolerance = index.ir().tolerances.linear.get();
    let derived = curved.diagonal().or_else(|| planar.diagonal()).map_or(
        cadmpeg_tessellate::Options::default().chord,
        |diagonal| (diagonal * CHORD_RATIO).max(tolerance * MIN_CHORD_TOLERANCES),
    );
    cadmpeg_tessellate::Options {
        chord: chord.unwrap_or(derived),
        angle: angle.unwrap_or(MESH_ANGLE),
        pcurve_tolerance: Some(tolerance / 2.0),
        max_vertices: MESH_MAX_VERTICES,
    }
}

#[cfg(test)]
mod tests {
    use cadmpeg_ir::features::geometry::FinitePoint3;
    use cadmpeg_ir::ids::{CoedgeId, FaceId, LoopId, PointId, ShellId, SurfaceId, VertexId};
    use cadmpeg_ir::index::ModelIndex;
    use cadmpeg_ir::math::Point3;
    use cadmpeg_ir::topology::{
        Coedge, Face, FaceLoops, Loop, LoopBoundary, LoopRing, Point, Sense, Vertex,
    };

    fn id<T>(mint: fn(String) -> Result<T, cadmpeg_ir::ids::IdentityError>, kind: &str) -> T {
        mint(format!("test:model:{kind}#datum")).expect("identity grammar")
    }

    fn chord(ir: &cadmpeg_ir::CadIr) -> f64 {
        let index = ModelIndex::new_model_only(ir);
        super::body_options(&index, &ir.geometry.bodies[0], None, None).chord
    }

    #[test]
    fn far_planar_face_keeps_the_chord_of_the_curved_faces() {
        let mut ir = cadmpeg_test_support::solids::solid_cylinder();
        let expected = chord(&ir);
        let far = FinitePoint3::new(Point3::new(1e7, 0.0, 0.0)).expect("finite position");
        let geometry = &mut ir.geometry;
        geometry
            .points
            .push(Point::new(id(PointId::mint, "point"), far, None));
        geometry.vertices.push(Vertex {
            id: id(VertexId::mint, "vertex"),
            point: id(PointId::mint, "point"),
            tolerance: None,
            native_ref: None,
        });
        let edge = cadmpeg_test_support::solids::closed_edge("datum", "bottom", "datum");
        geometry.coedges.push(Coedge {
            id: id(CoedgeId::mint, "coedge"),
            owner_loop: id(LoopId::mint, "loop"),
            edge: edge.id.clone(),
            radial_next: id(CoedgeId::mint, "coedge"),
            sense: Sense::Forward,
            pcurves: Vec::new(),
            use_curve: None,
            native_ref: None,
        });
        geometry.edges.push(edge);
        geometry.loops.push(Loop {
            id: id(LoopId::mint, "loop"),
            face: id(FaceId::mint, "face"),
            boundary: LoopBoundary::Ring(
                LoopRing::new(vec![id(CoedgeId::mint, "coedge")], Vec::new())
                    .expect("non-empty ring"),
            ),
            native_ref: None,
        });
        geometry.faces.push(Face {
            id: id(FaceId::mint, "face"),
            shell: ShellId::mint("test:model:shell#cylinder".to_owned()).expect("identity grammar"),
            surface: SurfaceId::mint("test:model:surface#bottom".to_owned())
                .expect("identity grammar"),
            sense: Sense::Forward,
            loops: FaceLoops::classified(id(LoopId::mint, "loop"), Vec::new()),
            name: None,
            color: None,
            tolerance: None,
            native_ref: None,
        });
        assert!((chord(&ir) - expected).abs() <= 1e-12 * expected);
    }
}
