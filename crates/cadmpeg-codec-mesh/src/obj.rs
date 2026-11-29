// SPDX-License-Identifier: Apache-2.0
//! Wavefront OBJ: one object for each mesh placement, its vertices in world
//! coordinates.

pub(crate) mod registry_ids;

use cadmpeg_ir::report::loss::LossNote;
use cadmpeg_ir::transform::Transform;

use crate::loss::MeshLossCode;
use crate::scene::{MeshFormat, Scene};

/// The OBJ text of `scene`, each vertex mapped by its placement and then by
/// `frame`, and the losses of the placements past the finite range.
pub(crate) fn write(scene: &Scene, frame: Transform) -> (Vec<u8>, Vec<LossNote>) {
    let (placements, mut past_range) = scene.placements(frame);
    let mut lines = vec!["# cadmpeg".to_owned()];
    // Indices are 1-based and count every vertex and normal written before.
    let mut vertices = 1_usize;
    let mut normals = 1_usize;
    for (number, placement) in placements.iter().enumerate() {
        let transform = placement.transform;
        let mirrored = transform.orientation().is_some_and(|sign| sign < 0.0);
        let mut object = Vec::new();
        let mut written = (0_usize, 0_usize);
        let mut finite = true;
        for primitive in &placement.mesh.primitives {
            let points = primitive
                .positions
                .iter()
                .map(|point| transform.apply_point(*point))
                .collect::<Option<Vec<_>>>();
            let triangles = primitive
                .triangles
                .iter()
                .map(|triangle| {
                    let [a, b, c] = triangle.map(|corner| usize::try_from(corner).ok());
                    Some([a?, b?, c?])
                })
                .collect::<Option<Vec<_>>>();
            let (Some(points), Some(triangles)) = (points, triangles) else {
                finite = false;
                break;
            };
            let turned = primitive.normals.as_ref().and_then(|normals| {
                normals
                    .iter()
                    .map(|normal| transform.apply_normal(*normal))
                    .collect::<Option<Vec<_>>>()
            });
            for point in &points {
                let point = point.get();
                object.push(format!("v {} {} {}", point.x, point.y, point.z));
            }
            if let Some(turned) = &turned {
                for normal in turned {
                    let normal = normal.as_raw();
                    object.push(format!("vn {} {} {}", normal.x, normal.y, normal.z));
                }
            }
            let vertex_base = vertices + written.0;
            let normal_base = normals + written.1;
            for [a, b, c] in triangles {
                let corners = if mirrored { [a, c, b] } else { [a, b, c] };
                let corners = corners.map(|corner| {
                    let vertex = vertex_base + corner;
                    if turned.is_some() {
                        format!("{vertex}//{}", normal_base + corner)
                    } else {
                        vertex.to_string()
                    }
                });
                object.push(format!("f {}", corners.join(" ")));
            }
            written.0 += points.len();
            written.1 += turned.map_or(0, |turned| turned.len());
        }
        if !finite {
            past_range.push(placement.mesh.name.clone());
            continue;
        }
        lines.push(format!("o {}_{number}", object_name(&placement.mesh.name)));
        lines.extend(object);
        vertices += written.0;
        normals += written.1;
    }
    let mut losses = Vec::new();
    if !past_range.is_empty() {
        losses.push(MeshLossCode::MeshPastRange.note(
            MeshFormat::Obj,
            format!(
                "{} placements leave the finite coordinate range and were not written: {}",
                past_range.len(),
                past_range.join("; ")
            ),
        ));
    }
    lines.push(String::new());
    (lines.join("\n").into_bytes(), losses)
}

/// `name` with whitespace replaced, so that it stays one OBJ token.
fn object_name(name: &str) -> String {
    name.chars()
        .map(|character| {
            if character.is_whitespace() {
                '_'
            } else {
                character
            }
        })
        .collect()
}
