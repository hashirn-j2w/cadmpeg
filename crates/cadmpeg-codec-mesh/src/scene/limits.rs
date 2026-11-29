// SPDX-License-Identifier: Apache-2.0
//! The tessellation limits of one body.

use cadmpeg_ir::geometry::SolvedSurfaceGeometry;
use cadmpeg_ir::index::{ModelIndex, StandardIndex};
use cadmpeg_ir::math::Point3;
use cadmpeg_ir::topology::Body;

/// Mesh chord as a share of a body's box diagonal.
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

/// The tessellation limits of `body`: a chord of a fixed share of its
/// vertex-and-carrier box diagonal, the angle [`MESH_ANGLE`], and pcurves to
/// half the model tolerance. `chord` and `angle` replace the derived values.
pub(super) fn body_options(
    index: &ModelIndex<'_>,
    body: &Body,
    chord: Option<f64>,
    angle: Option<f64>,
) -> cadmpeg_tessellate::Options {
    let query = StandardIndex;
    let mut low = [f64::INFINITY; 3];
    let mut high = [f64::NEG_INFINITY; 3];
    let mut grow = |position: Point3| {
        for (axis, value) in [position.x, position.y, position.z].into_iter().enumerate() {
            low[axis] = low[axis].min(value);
            high[axis] = high[axis].max(value);
        }
    };
    let geometry = &index.ir().geometry;
    let faces = geometry
        .stated_body_regions(&body.id)
        .flat_map(cadmpeg_ir::topology::Region::stated_shells)
        .flat_map(|shell| geometry.stated_shell_faces(shell));
    for face in faces {
        if let Some(geometry) = index
            .surfaces(face.surface.as_str(), query)
            .and_then(|surface| surface.geometry.solved())
        {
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
    let diagonal = (0..3)
        .map(|axis| (high[axis] - low[axis]).powi(2))
        .sum::<f64>()
        .sqrt();
    let tolerance = index.ir().tolerances.linear.get();
    let derived = if diagonal.is_finite() && diagonal > 0.0 {
        (diagonal * CHORD_RATIO).max(tolerance * MIN_CHORD_TOLERANCES)
    } else {
        cadmpeg_tessellate::Options::default().chord
    };
    cadmpeg_tessellate::Options {
        chord: chord.unwrap_or(derived),
        angle: angle.unwrap_or(MESH_ANGLE),
        pcurve_tolerance: Some(tolerance / 2.0),
        max_vertices: MESH_MAX_VERTICES,
    }
}
