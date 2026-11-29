// SPDX-License-Identifier: Apache-2.0
//! STL: binary or ASCII facets in world coordinates.
//!
//! Each facet states the unit normal of its corners' winding. A binary
//! facet holds binary32 values; an ASCII facet holds each value to the
//! precision of the scene.

pub(crate) mod registry_ids;

use cadmpeg_core::convert::f32_from_f64;
use cadmpeg_core::CodecError;
use cadmpeg_ir::math::{Point3, Vector3};
use cadmpeg_ir::report::loss::LossNote;
use cadmpeg_ir::transform::Transform;

use crate::loss::MeshLossCode;
use crate::scene::{MeshFormat, Scene};

/// Binary STL header. It does not start with `solid`, so that no reader
/// takes the file for ASCII.
const HEADER: &[u8] = b"cadmpeg binary STL";
const HEADER_LENGTH: usize = 80;
/// Name of the ASCII solid.
const SOLID: &str = "cadmpeg";

/// The STL file of `scene`, each vertex mapped by its placement and then by
/// `frame`: ASCII where `ascii`, else binary. Also returns the losses of the
/// placements and facets past the finite or binary32 range.
///
/// # Errors
///
/// Returns [`CodecError::InvalidInput`] where a binary file would hold more
/// facets than its `u32` count states.
pub(crate) fn write(
    scene: &Scene,
    frame: Transform,
    ascii: bool,
) -> Result<(Vec<u8>, Vec<LossNote>), CodecError> {
    let (placements, mut past_range) = scene.placements(frame);
    let mut facets = Vec::new();
    for placement in &placements {
        let transform = placement.transform;
        let mirrored = transform.orientation().is_some_and(|sign| sign < 0.0);
        let mut own = Vec::new();
        let finite = placement.mesh.primitives.iter().all(|primitive| {
            primitive.triangles.iter().all(|triangle| {
                let corners = triangle.map(|corner| {
                    let corner = usize::try_from(corner).ok()?;
                    transform.apply_point(*primitive.positions.get(corner)?)
                });
                let [Some(a), Some(b), Some(c)] = corners else {
                    return false;
                };
                let [a, b, c] = [a.get(), b.get(), c.get()];
                own.push(if mirrored { [a, c, b] } else { [a, b, c] });
                true
            })
        });
        if finite {
            facets.extend(own);
        } else {
            past_range.push(placement.mesh.name.clone());
        }
    }
    let mut losses = Vec::new();
    let bytes = if ascii {
        ascii_file(&facets)
    } else {
        let (bytes, narrowed) = binary_file(&facets)?;
        if narrowed > 0 {
            past_range.push(format!("{narrowed} facets past the binary32 range"));
        }
        losses.push(MeshLossCode::VertexPrecision.note(
            MeshFormat::Stl,
            "normals and vertices were written as binary32 values",
        ));
        bytes
    };
    if !past_range.is_empty() {
        losses.push(MeshLossCode::MeshPastRange.note(
            MeshFormat::Stl,
            format!(
                "{} placements leave the coordinate range and were not written: {}",
                past_range.len(),
                past_range.join("; ")
            ),
        ));
    }
    Ok((bytes, losses))
}

/// The unit normal of the counterclockwise corners `facet`, or zero for a
/// facet of no area.
fn normal([first, second, third]: [Point3; 3]) -> Vector3 {
    let along = Vector3::new(second.x - first.x, second.y - first.y, second.z - first.z);
    let across = Vector3::new(third.x - first.x, third.y - first.y, third.z - first.z);
    let cross = Vector3::new(
        along.y * across.z - along.z * across.y,
        along.z * across.x - along.x * across.z,
        along.x * across.y - along.y * across.x,
    );
    let length = (cross.x * cross.x + cross.y * cross.y + cross.z * cross.z).sqrt();
    if length > 0.0 && length.is_finite() {
        Vector3::new(cross.x / length, cross.y / length, cross.z / length)
    } else {
        Vector3::new(0.0, 0.0, 0.0)
    }
}

fn ascii_file(facets: &[[Point3; 3]]) -> Vec<u8> {
    let mut lines = vec![format!("solid {SOLID}")];
    for facet in facets {
        let normal = normal(*facet);
        lines.push(format!(
            "facet normal {:e} {:e} {:e}",
            normal.x, normal.y, normal.z
        ));
        lines.push("outer loop".to_owned());
        for point in facet {
            lines.push(format!("vertex {:e} {:e} {:e}", point.x, point.y, point.z));
        }
        lines.push("endloop".to_owned());
        lines.push("endfacet".to_owned());
    }
    lines.push(format!("endsolid {SOLID}"));
    lines.push(String::new());
    lines.join("\n").into_bytes()
}

/// The binary file of `facets`, and the count of facets left out because a
/// value passes the binary32 range.
fn binary_file(facets: &[[Point3; 3]]) -> Result<(Vec<u8>, usize), CodecError> {
    let mut records = Vec::new();
    let mut narrowed = 0_usize;
    let mut count = 0_u32;
    for facet in facets {
        let normal = normal(*facet);
        let values = [normal.x, normal.y, normal.z]
            .into_iter()
            .chain(facet.iter().flat_map(|point| [point.x, point.y, point.z]))
            .map(f32_from_f64)
            .collect::<Option<Vec<f32>>>();
        let Some(values) = values else {
            narrowed += 1;
            continue;
        };
        let Some(next) = count.checked_add(1) else {
            return Err(CodecError::InvalidInput(
                "the STL file passes the u32 facet count it states".to_owned(),
            ));
        };
        count = next;
        for value in values {
            records.extend_from_slice(&value.to_le_bytes());
        }
        records.extend_from_slice(&0_u16.to_le_bytes());
    }
    let mut out = HEADER.to_vec();
    out.resize(HEADER_LENGTH, 0);
    out.extend_from_slice(&count.to_le_bytes());
    out.extend(records);
    Ok((out, narrowed))
}
