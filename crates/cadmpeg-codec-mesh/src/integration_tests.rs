// SPDX-License-Identifier: Apache-2.0
//! Whole writes of the fixtures, read back against the format specifications
//! and the fixtures' geometry.

use base64::{engine::general_purpose::STANDARD, Engine as _};
use cadmpeg_ir::codec::write::SceneOptions;
use cadmpeg_ir::scalar::{PositiveAngle, PositiveLength};
use cadmpeg_ir::topology::Color;
use cadmpeg_test_support::solids::{CYLINDER_HEIGHT, CYLINDER_RADIUS};

use crate::test_support::{
    area, assembly, bounds, cylinder, encode, loss_codes, read_glb, read_obj, unit_cube,
    watertight, world_triangles, Glb, ASSEMBLY_OFFSET, CUBE_EDGE,
};
use crate::{GltfCodec, ObjCodec, StlCodec};

/// Metres per millimetre: glTF states metres.
const METRES: f64 = 1e-3;
/// Agreement of binary32 coordinates with their binary64 source, in metres.
const BINARY32_METRES: f64 = 1e-7;
/// Agreement of binary32 coordinates with their binary64 source, in
/// millimetres.
const BINARY32_MILLIMETRES: f64 = 1e-4;

fn glb(
    ir: &cadmpeg_ir::CadIr,
    scene: SceneOptions,
) -> (Glb, cadmpeg_ir::report::export::ExportReport) {
    let (bytes, report) = encode(&GltfCodec, ir, None, scene);
    (read_glb(&bytes), report)
}

fn assert_close(actual: [f64; 3], expected: [f64; 3], tolerance: f64) {
    for axis in 0..3 {
        assert!(
            (actual[axis] - expected[axis]).abs() <= tolerance,
            "{actual:?} != {expected:?}"
        );
    }
}

#[test]
fn glb_of_the_cube_is_a_valid_container_in_metres_and_y_up() {
    let (file, report) = glb(&unit_cube(), SceneOptions::DEFAULT);
    let document = &file.json;
    assert_eq!(document["asset"]["version"], "2.0");
    for accessor in document["accessors"].as_array().unwrap() {
        if accessor["type"] == "VEC3" && accessor.get("min").is_some() {
            let index = document["accessors"]
                .as_array()
                .unwrap()
                .iter()
                .position(|candidate| candidate == accessor)
                .unwrap();
            let values = crate::test_support::vec3s(document, &file.bin, index);
            for axis in 0..3 {
                let low = values
                    .iter()
                    .map(|value| value[axis])
                    .fold(f32::INFINITY, f32::min);
                let high = values
                    .iter()
                    .map(|value| value[axis])
                    .fold(f32::NEG_INFINITY, f32::max);
                assert_eq!(accessor["min"][axis].as_f64().unwrap(), f64::from(low));
                assert_eq!(accessor["max"][axis].as_f64().unwrap(), f64::from(high));
            }
        }
    }
    let triangles: Vec<_> = world_triangles(&file)
        .into_iter()
        .map(|(points, _)| points)
        .collect();
    assert!(
        triangles.len() >= 12,
        "six faces, two triangles at least each"
    );
    assert!(
        triangles.iter().all(|triangle| area(*triangle) > 0.0),
        "no degenerate triangle"
    );
    // Model (x, y, z) in millimetres is glTF (x, z, -y) in metres.
    let edge = CUBE_EDGE * METRES;
    let (low, high) = bounds(triangles);
    assert_close(low, [0.0, 0.0, -edge], BINARY32_METRES);
    assert_close(high, [edge, edge, 0.0], BINARY32_METRES);
    let codes = loss_codes(&report);
    assert!(
        codes.contains(&"gltf/export.brep-tessellated".to_owned()),
        "{codes:?}"
    );
    assert!(
        codes.contains(&"gltf/export.vertex-precision".to_owned()),
        "{codes:?}"
    );
}

#[test]
fn cube_is_watertight_after_welding_by_position() {
    let (file, _) = glb(&unit_cube(), SceneOptions::DEFAULT);
    let triangles: Vec<_> = world_triangles(&file)
        .into_iter()
        .map(|(points, _)| points)
        .collect();
    let (closed, vertices) = watertight(&triangles, BINARY32_METRES);
    assert!(closed, "each edge is used once in each direction");
    // A closed surface of genus 0: V - E + F = 2, with E = 3F/2.
    let faces = triangles.len();
    assert_eq!(2 * vertices, faces + 4);
}

#[test]
fn tighter_chord_gives_more_triangles_within_the_cylinder() {
    let options = |chord: f64| SceneOptions {
        chord: PositiveLength::new(chord),
        angle: Some(PositiveAngle::QUARTER_TURN),
        ..SceneOptions::DEFAULT
    };
    let count = |chord: f64| {
        let (file, _) = glb(&cylinder(), options(chord));
        world_triangles(&file)
            .into_iter()
            .map(|(points, _)| points)
            .collect::<Vec<_>>()
    };
    let coarse = count(1.0);
    let fine = count(0.01);
    assert!(
        fine.len() > coarse.len(),
        "{} <= {}",
        fine.len(),
        coarse.len()
    );
    // glTF (x, y, z) is model (x, -z, y): the axis of the cylinder is +Y.
    let radius = CYLINDER_RADIUS * METRES;
    for point in fine.iter().flatten() {
        let distance = (point[0] * point[0] + point[2] * point[2]).sqrt();
        assert!(distance <= radius + BINARY32_METRES, "{point:?}");
    }
    let (low, high) = bounds(fine);
    assert_close(low, [-radius, 0.0, -radius], BINARY32_METRES);
    assert_close(
        high,
        [radius, CYLINDER_HEIGHT * METRES, radius],
        BINARY32_METRES,
    );
}

#[test]
fn assembly_places_one_mesh_at_each_occurrence() {
    let (file, _) = glb(&assembly(), SceneOptions::DEFAULT);
    let document = &file.json;
    assert_eq!(document["meshes"].as_array().unwrap().len(), 1);
    let placed = document["nodes"]
        .as_array()
        .unwrap()
        .iter()
        .filter(|node| node.get("mesh").is_some())
        .count();
    assert_eq!(placed, 2);
    let triangles: Vec<_> = world_triangles(&file)
        .into_iter()
        .map(|(points, _)| points)
        .collect();
    let edge = CUBE_EDGE * METRES;
    let (low, high) = bounds(triangles);
    assert_close(low, [0.0, 0.0, -edge], BINARY32_METRES);
    assert_close(
        high,
        [ASSEMBLY_OFFSET * METRES + edge, edge, 0.0],
        BINARY32_METRES,
    );
}

#[test]
fn gltf_json_embeds_the_buffer_as_a_data_uri() {
    let (bytes, _) = encode(
        &GltfCodec,
        &assembly(),
        Some("json-2.0"),
        SceneOptions::DEFAULT,
    );
    let json: serde_json::Value =
        cadmpeg_core::serde_erase::json::from_slice(&bytes).expect("a JSON document");
    let buffer = &json["buffers"][0];
    let uri = buffer["uri"].as_str().unwrap();
    let encoded = uri
        .strip_prefix("data:application/octet-stream;base64,")
        .unwrap();
    let bin = STANDARD.decode(encoded).expect("base64");
    assert_eq!(
        Some(u64::try_from(bin.len()).unwrap()),
        buffer["byteLength"].as_u64()
    );
    let (binary, _) = glb(&assembly(), SceneOptions::DEFAULT);
    let embedded = Glb { json, bin };
    assert_eq!(
        world_triangles(&embedded).len(),
        world_triangles(&binary).len()
    );
}

#[test]
fn obj_holds_every_placement_in_world_millimetres() {
    let ir = assembly();
    let (bytes, report) = encode(&ObjCodec, &ir, None, SceneOptions::DEFAULT);
    let (file, _) = glb(&ir, SceneOptions::DEFAULT);
    let expected = world_triangles(&file).len();
    let text = String::from_utf8(bytes).expect("OBJ is UTF-8");
    let (vertices, normals, faces) = read_obj(&text);
    assert_eq!(faces.len(), expected);
    assert_eq!(normals.len(), vertices.len());
    assert!(faces.iter().all(|face| face.len() == 3));
    assert!(faces
        .iter()
        .flatten()
        .all(|index| (1..=vertices.len()).contains(index)));
    let triangles: Vec<[[f64; 3]; 3]> = faces
        .iter()
        .map(|face| std::array::from_fn(|corner| vertices[face[corner] - 1]))
        .collect();
    let (low, high) = bounds(triangles);
    assert_close(low, [0.0, 0.0, 0.0], BINARY32_MILLIMETRES);
    assert_close(
        high,
        [ASSEMBLY_OFFSET + CUBE_EDGE, CUBE_EDGE, CUBE_EDGE],
        BINARY32_MILLIMETRES,
    );
    assert!(loss_codes(&report).contains(&"obj/export.brep-tessellated".to_owned()));
}

#[test]
fn binary_stl_counts_its_facets_and_states_unit_normals() {
    let ir = unit_cube();
    let (bytes, report) = encode(&StlCodec, &ir, None, SceneOptions::DEFAULT);
    let (file, _) = glb(&ir, SceneOptions::DEFAULT);
    assert!(bytes.len() >= 84);
    assert!(
        !bytes.starts_with(b"solid"),
        "a binary header does not start with solid"
    );
    let count = usize::try_from(u32::from_le_bytes(bytes[80..84].try_into().unwrap())).unwrap();
    assert_eq!(count, (bytes.len() - 84) / 50);
    assert_eq!((bytes.len() - 84) % 50, 0);
    assert_eq!(count, world_triangles(&file).len());
    for record in bytes[84..].chunks_exact(50) {
        let value = |index: usize| {
            f64::from(f32::from_le_bytes(
                record[index * 4..index * 4 + 4].try_into().unwrap(),
            ))
        };
        let normal = [value(0), value(1), value(2)];
        let length = normal
            .iter()
            .map(|component| component * component)
            .sum::<f64>()
            .sqrt();
        assert!((length - 1.0).abs() < 1e-6, "unit normal");
        let corners = [3, 6, 9].map(|at| [value(at), value(at + 1), value(at + 2)]);
        let cross = crate::test_support::cross(corners);
        let agreement: f64 = (0..3).map(|axis| cross[axis] * normal[axis]).sum();
        assert!(agreement > 0.0, "the normal agrees with the winding");
    }
    assert!(loss_codes(&report).contains(&"stl/export.vertex-precision".to_owned()));
}

#[test]
fn ascii_stl_holds_the_same_facets() {
    let ir = unit_cube();
    let (bytes, _) = encode(&StlCodec, &ir, Some("ascii"), SceneOptions::DEFAULT);
    let (binary, _) = encode(&StlCodec, &ir, None, SceneOptions::DEFAULT);
    let text = String::from_utf8(bytes).expect("ASCII STL is UTF-8");
    assert!(text.starts_with("solid "));
    assert!(text.trim_end().ends_with("endsolid cadmpeg"));
    let facets = text
        .lines()
        .filter(|line| line.starts_with("facet normal"))
        .count();
    let vertices = text
        .lines()
        .filter(|line| line.starts_with("vertex"))
        .count();
    assert_eq!(facets, (binary.len() - 84) / 50);
    assert_eq!(vertices, 3 * facets);
}

#[test]
fn body_colour_becomes_the_base_colour_of_a_material() {
    let mut ir = unit_cube();
    let red = Color::new(1.0, 0.0, 0.0, 1.0).unwrap();
    ir.geometry.bodies[0].color = Some(red);
    let (file, _) = glb(&ir, SceneOptions::DEFAULT);
    let materials = file.json["materials"].as_array().unwrap();
    assert_eq!(materials.len(), 1);
    assert_eq!(
        materials[0]["pbrMetallicRoughness"]["baseColorFactor"],
        cadmpeg_core::json!([1.0, 0.0, 0.0, 1.0])
    );
    assert!(world_triangles(&file)
        .iter()
        .all(|(_, material)| *material == Some(0)));
    let (_, report) = encode(&ObjCodec, &ir, None, SceneOptions::DEFAULT);
    assert!(loss_codes(&report).contains(&"obj/export.color-not-written".to_owned()));
}

#[test]
fn empty_document_writes_an_empty_scene_and_charges_it() {
    let ir = cadmpeg_ir::CadIr::empty();
    let (bytes, report) = encode(&GltfCodec, &ir, None, SceneOptions::DEFAULT);
    let file = read_glb(&bytes);
    assert!(file.bin.is_empty());
    assert!(world_triangles(&file).is_empty());
    let codes = loss_codes(&report);
    assert!(
        codes.iter().any(|code| code.ends_with("output.empty")),
        "{codes:?}"
    );
}

#[test]
fn stored_meshes_are_written_by_role() {
    use cadmpeg_ir::tessellation::Meshed;
    let mut ir = cadmpeg_ir::CadIr::empty();
    cadmpeg_ir::examples::add_document_root(&mut ir);
    let root = ir.model.product_definitions[0].id.clone();
    ir.model
        .tessellations
        .push(crate::test_support::triangle_mesh(
            "test:mesh:tessellation#definition",
            Meshed::Definition {
                definition: root,
                name: None,
                color: None,
                visible: None,
            },
        ));
    ir.model
        .tessellations
        .push(crate::test_support::triangle_mesh(
            "test:mesh:tessellation#unresolved",
            Meshed::Unresolved,
        ));
    let (file, report) = glb(&ir, SceneOptions::DEFAULT);
    assert_eq!(world_triangles(&file).len(), 2);
    let codes = loss_codes(&report);
    assert!(
        codes.contains(&"gltf/export.mesh-role-unresolved".to_owned()),
        "{codes:?}"
    );
    assert!(
        !codes.iter().any(|code| code.ends_with("output.empty")),
        "{codes:?}"
    );
}

#[test]
fn display_mesh_of_a_meshed_body_is_not_written_and_is_charged() {
    use cadmpeg_ir::tessellation::Meshed;
    let plain = world_triangles(&glb(&unit_cube(), SceneOptions::DEFAULT).0).len();
    let mut ir = unit_cube();
    let body = ir.geometry.bodies[0].id.clone();
    ir.model
        .tessellations
        .push(crate::test_support::triangle_mesh(
            "test:mesh:tessellation#display",
            Meshed::Body {
                body,
                faces: Vec::new(),
            },
        ));
    let (file, report) = glb(&ir, SceneOptions::DEFAULT);
    assert_eq!(world_triangles(&file).len(), plain);
    let codes = loss_codes(&report);
    assert!(
        codes.contains(&"gltf/export.display-mesh-not-written".to_owned()),
        "{codes:?}"
    );
}

#[test]
fn refused_face_is_charged_and_the_rest_is_written() {
    let mut ir = unit_cube();
    let plain = world_triangles(&glb(&ir, SceneOptions::DEFAULT).0).len();
    let surface = ir.geometry.faces[0].surface.clone();
    ir.geometry
        .surfaces
        .retain(|candidate| candidate.id != surface);
    let (bytes, report) = encode(&GltfCodec, &ir, None, SceneOptions::DEFAULT);
    let written = world_triangles(&read_glb(&bytes)).len();
    assert!(written > 0 && written < plain, "{written} of {plain}");
    let codes = loss_codes(&report);
    assert!(
        codes.contains(&"gltf/export.face-not-written".to_owned()),
        "{codes:?}"
    );
}
