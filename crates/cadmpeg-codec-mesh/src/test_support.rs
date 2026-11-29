// SPDX-License-Identifier: Apache-2.0
//! Fixtures and readers of written files for crate tests.

use cadmpeg_ir::codec::write::{target::TargetRequest, EncodeInput, Encoder, SceneOptions};
use cadmpeg_ir::ids::{OccurrenceId, ProductDefinitionId};
use cadmpeg_ir::products::{Occurrence, ProductDefinition, Storage};
use cadmpeg_ir::report::export::ExportReport;
use cadmpeg_ir::transform::Transform;
use cadmpeg_ir::CadIr;
use serde_json::Value;

/// Offset of the second cube of [`assembly`] along +X, in millimetres.
pub(crate) const ASSEMBLY_OFFSET: f64 = 100.0;
/// Edge length of the unit cube fixture, in millimetres.
pub(crate) const CUBE_EDGE: f64 = 10.0;

/// The bytes and report that `codec` writes for `ir` in the dialect
/// `dialect`, or the codec's default, with the scene options `scene`.
pub(crate) fn encode(
    codec: &impl Encoder,
    ir: &CadIr,
    dialect: Option<&str>,
    scene: SceneOptions,
) -> (Vec<u8>, ExportReport) {
    let mut input = EncodeInput::new(ir, None).with_scene(scene);
    if let Some(dialect) = dialect {
        input = input.with_target(TargetRequest::Explicit(dialect));
    }
    let plan = codec.plan(input).expect("plan the write");
    let mut bytes = Vec::new();
    let report = plan.write_to(&mut bytes).expect("write");
    (bytes, report)
}

/// The local codes of the losses of `report`.
pub(crate) fn loss_codes(report: &ExportReport) -> Vec<String> {
    report
        .losses
        .iter()
        .map(|loss| loss.code.to_string())
        .collect()
}

pub(crate) fn unit_cube() -> CadIr {
    cadmpeg_ir::examples::unit_cube().expect("unit cube")
}

pub(crate) fn cylinder() -> CadIr {
    let mut ir = cadmpeg_test_support::solids::solid_cylinder();
    cadmpeg_ir::examples::add_document_root(&mut ir);
    ir
}

/// The unit cube as a part that the root places twice: at the origin and
/// [`ASSEMBLY_OFFSET`] along +X.
pub(crate) fn assembly() -> CadIr {
    let mut ir = unit_cube();
    let part = ProductDefinitionId::compose(
        &cadmpeg_ir::identity_namespace!("test", "mesh", "definition"),
        cadmpeg_ir::identity_key!("cube"),
    );
    let mut definition = ProductDefinition::new(part.clone(), Storage::Embedded);
    definition.source_name = Some("cube".to_owned());
    let root = ir
        .model
        .product_definitions
        .iter_mut()
        .find(|definition| definition.is_root())
        .expect("the unit cube states a root");
    definition.bodies = std::mem::take(&mut root.bodies);
    let placements = [
        ("left", Transform::identity()),
        (
            "right",
            Transform::affine([
                [1.0, 0.0, 0.0, ASSEMBLY_OFFSET],
                [0.0, 1.0, 0.0, 0.0],
                [0.0, 0.0, 1.0, 0.0],
            ])
            .expect("finite"),
        ),
    ];
    for (name, transform) in placements {
        let id = OccurrenceId::compose(
            &cadmpeg_ir::identity_namespace!("test", "mesh", "occurrence"),
            cadmpeg_ir::ids::IdentityKey::encode_segment(name),
        );
        root.occurrences.push(id.clone());
        let mut occurrence = Occurrence::new(id, part.clone(), Some(transform));
        occurrence.name = Some(name.to_owned());
        ir.model.occurrences.push(occurrence);
    }
    ir.model.product_definitions.push(definition);
    ir
}

/// A GLB file read back: the JSON document and the binary chunk.
pub(crate) struct Glb {
    pub(crate) json: Value,
    pub(crate) bin: Vec<u8>,
}

fn word(bytes: &[u8], at: usize) -> u32 {
    u32::from_le_bytes(bytes[at..at + 4].try_into().expect("four bytes"))
}

/// Reads `bytes` as a GLB container and checks its header and chunks
/// against the GLB format: magic, version 2, the total length, 4-byte
/// aligned chunks, a JSON chunk padded with spaces, and a binary chunk
/// padded with zeros that holds the buffer.
pub(crate) fn read_glb(bytes: &[u8]) -> Glb {
    assert_eq!(&bytes[0..4], b"glTF", "magic");
    assert_eq!(word(bytes, 4), 2, "version");
    assert_eq!(
        usize::try_from(word(bytes, 8)).unwrap(),
        bytes.len(),
        "length"
    );
    let json_length = usize::try_from(word(bytes, 12)).unwrap();
    assert_eq!(&bytes[16..20], b"JSON");
    assert_eq!(json_length % 4, 0, "JSON chunk alignment");
    let json_bytes = &bytes[20..20 + json_length];
    let text = std::str::from_utf8(json_bytes).expect("JSON chunk is UTF-8");
    let trimmed = text.trim_end_matches(' ');
    assert!(text.len() - trimmed.len() < 4, "JSON padding");
    let json: Value = serde_json::from_str(trimmed).expect("JSON chunk parses");
    let mut at = 20 + json_length;
    let mut bin = Vec::new();
    if at < bytes.len() {
        let bin_length = usize::try_from(word(bytes, at)).unwrap();
        assert_eq!(&bytes[at + 4..at + 8], b"BIN\0");
        assert_eq!(bin_length % 4, 0, "BIN chunk alignment");
        bin = bytes[at + 8..at + 8 + bin_length].to_vec();
        at += 8 + bin_length;
        let declared = usize::try_from(json["buffers"][0]["byteLength"].as_u64().unwrap()).unwrap();
        assert!(
            declared <= bin.len() && bin.len() - declared < 4,
            "buffer length"
        );
        assert!(bin[declared..].iter().all(|byte| *byte == 0), "BIN padding");
        bin.truncate(declared);
    }
    assert_eq!(at, bytes.len(), "no bytes after the chunks");
    Glb { json, bin }
}

/// The bytes of accessor `index` of `document`, checked against its buffer
/// view and the buffer `bin`, with its count.
fn accessor_bytes<'bin>(
    document: &Value,
    bin: &'bin [u8],
    index: usize,
    width: usize,
) -> (&'bin [u8], usize) {
    let accessor = &document["accessors"][index];
    let view = &document["bufferViews"]
        [usize::try_from(accessor["bufferView"].as_u64().unwrap()).unwrap()];
    let offset = usize::try_from(view["byteOffset"].as_u64().unwrap_or(0)).unwrap();
    let length = usize::try_from(view["byteLength"].as_u64().unwrap()).unwrap();
    let count = usize::try_from(accessor["count"].as_u64().unwrap()).unwrap();
    assert_eq!(offset % 4, 0, "view alignment");
    assert_eq!(count * width, length, "accessor count matches its view");
    assert!(offset + length <= bin.len(), "view inside the buffer");
    (&bin[offset..offset + length], count)
}

/// The `VEC3` float values of accessor `index`.
pub(crate) fn vec3s(document: &Value, bin: &[u8], index: usize) -> Vec<[f32; 3]> {
    assert_eq!(document["accessors"][index]["componentType"], 5126);
    assert_eq!(document["accessors"][index]["type"], "VEC3");
    let (bytes, _) = accessor_bytes(document, bin, index, 12);
    bytes
        .chunks_exact(12)
        .map(|chunk| {
            std::array::from_fn(|axis| {
                f32::from_le_bytes(chunk[axis * 4..axis * 4 + 4].try_into().unwrap())
            })
        })
        .collect()
}

/// The `u32` scalar values of accessor `index`.
pub(crate) fn indices(document: &Value, bin: &[u8], index: usize) -> Vec<u32> {
    assert_eq!(document["accessors"][index]["componentType"], 5125);
    assert_eq!(document["accessors"][index]["type"], "SCALAR");
    let (bytes, _) = accessor_bytes(document, bin, index, 4);
    bytes
        .chunks_exact(4)
        .map(|chunk| u32::from_le_bytes(chunk.try_into().unwrap()))
        .collect()
}

type Matrix = [[f64; 4]; 4];

fn multiply(left: &Matrix, right: &Matrix) -> Matrix {
    std::array::from_fn(|row| {
        std::array::from_fn(|column| {
            (0..4)
                .map(|inner| left[row][inner] * right[inner][column])
                .sum()
        })
    })
}

fn node_matrix(node: &Value) -> Matrix {
    let mut matrix = [[0.0; 4]; 4];
    for (axis, row) in matrix.iter_mut().enumerate() {
        row[axis] = 1.0;
    }
    if let Some(values) = node["matrix"].as_array() {
        for (index, value) in values.iter().enumerate() {
            matrix[index % 4][index / 4] = value.as_f64().unwrap();
        }
    }
    matrix
}

/// The triangles of every mesh placement of the default scene of a glTF
/// document, in world coordinates, with each primitive's material index.
pub(crate) fn world_triangles(glb: &Glb) -> Vec<([[f64; 3]; 3], Option<u64>)> {
    let document = &glb.json;
    let scene = usize::try_from(document["scene"].as_u64().unwrap()).unwrap();
    let mut pending: Vec<(usize, Matrix)> = document["scenes"][scene]["nodes"]
        .as_array()
        .unwrap()
        .iter()
        .map(|node| {
            (
                usize::try_from(node.as_u64().unwrap()).unwrap(),
                node_matrix(&Value::Null),
            )
        })
        .collect();
    let mut out = Vec::new();
    while let Some((index, parent)) = pending.pop() {
        let node = &document["nodes"][index];
        let world = multiply(&parent, &node_matrix(node));
        if let Some(mesh) = node["mesh"].as_u64() {
            let mesh = &document["meshes"][usize::try_from(mesh).unwrap()];
            for primitive in mesh["primitives"].as_array().unwrap() {
                assert_eq!(primitive["mode"], 4, "triangles");
                let position =
                    usize::try_from(primitive["attributes"]["POSITION"].as_u64().unwrap()).unwrap();
                let positions = vec3s(document, &glb.bin, position);
                if let Some(normal) = primitive["attributes"]["NORMAL"].as_u64() {
                    let normals = vec3s(document, &glb.bin, usize::try_from(normal).unwrap());
                    assert_eq!(normals.len(), positions.len());
                }
                let corners = indices(
                    document,
                    &glb.bin,
                    usize::try_from(primitive["indices"].as_u64().unwrap()).unwrap(),
                );
                assert_eq!(corners.len() % 3, 0);
                assert!(
                    corners
                        .iter()
                        .all(|corner| usize::try_from(*corner).unwrap() < positions.len()),
                    "indices in range"
                );
                for triangle in corners.chunks_exact(3) {
                    let points = std::array::from_fn(|corner| {
                        let vertex = positions[usize::try_from(triangle[corner]).unwrap()];
                        let local = [
                            f64::from(vertex[0]),
                            f64::from(vertex[1]),
                            f64::from(vertex[2]),
                            1.0,
                        ];
                        std::array::from_fn(|axis| {
                            (0..4).map(|inner| world[axis][inner] * local[inner]).sum()
                        })
                    });
                    out.push((points, primitive["material"].as_u64()));
                }
            }
        }
        for child in node["children"].as_array().into_iter().flatten() {
            pending.push((usize::try_from(child.as_u64().unwrap()).unwrap(), world));
        }
    }
    out
}

/// The componentwise least and greatest corner of `triangles`.
pub(crate) fn bounds(triangles: impl IntoIterator<Item = [[f64; 3]; 3]>) -> ([f64; 3], [f64; 3]) {
    let mut low = [f64::INFINITY; 3];
    let mut high = [f64::NEG_INFINITY; 3];
    for point in triangles.into_iter().flatten() {
        for axis in 0..3 {
            low[axis] = low[axis].min(point[axis]);
            high[axis] = high[axis].max(point[axis]);
        }
    }
    (low, high)
}

/// Whether `triangles`, welded by position to `tolerance`, form a closed
/// oriented surface: each edge is used once in each direction. Also
/// returns the welded vertex count.
pub(crate) fn watertight(triangles: &[[[f64; 3]; 3]], tolerance: f64) -> (bool, usize) {
    let mut welded: Vec<[f64; 3]> = Vec::new();
    let mut weld = |point: [f64; 3]| {
        let close =
            |known: &[f64; 3]| (0..3).all(|axis| (known[axis] - point[axis]).abs() <= tolerance);
        welded.iter().position(close).unwrap_or_else(|| {
            welded.push(point);
            welded.len() - 1
        })
    };
    let mut edges: std::collections::BTreeMap<(usize, usize), usize> =
        std::collections::BTreeMap::new();
    for triangle in triangles {
        let corners = triangle.map(&mut weld);
        for (from, to) in [(0, 1), (1, 2), (2, 0)] {
            *edges.entry((corners[from], corners[to])).or_default() += 1;
        }
    }
    let closed = edges
        .iter()
        .all(|((from, to), count)| *count == 1 && edges.get(&(*to, *from)) == Some(&1));
    (closed, welded.len())
}

/// The area of `triangle`.
pub(crate) fn area(triangle: [[f64; 3]; 3]) -> f64 {
    let cross = cross(triangle);
    (cross[0] * cross[0] + cross[1] * cross[1] + cross[2] * cross[2]).sqrt() / 2.0
}

/// The cross product of the two edges of `triangle` from its first corner:
/// the normal of its counterclockwise winding, twice its area long.
pub(crate) fn cross([first, second, third]: [[f64; 3]; 3]) -> [f64; 3] {
    let along: [f64; 3] = std::array::from_fn(|axis| second[axis] - first[axis]);
    let across: [f64; 3] = std::array::from_fn(|axis| third[axis] - first[axis]);
    [
        along[1] * across[2] - along[2] * across[1],
        along[2] * across[0] - along[0] * across[2],
        along[0] * across[1] - along[1] * across[0],
    ]
}

/// The vertices and 1-based faces of an OBJ text, each face's vertex
/// indices read from its `v`, `v/t`, or `v//n` corners.
pub(crate) fn read_obj(text: &str) -> (Vec<[f64; 3]>, Vec<usize>, Vec<Vec<usize>>) {
    let mut vertices = Vec::new();
    let mut normals = Vec::new();
    let mut faces = Vec::new();
    for line in text.lines() {
        let mut fields = line.split_whitespace();
        match fields.next() {
            Some("v") => {
                let values: Vec<f64> = fields.map(|field| field.parse().unwrap()).collect();
                vertices.push([values[0], values[1], values[2]]);
            }
            Some("vn") => normals.push(normals.len() + 1),
            Some("f") => faces.push(
                fields
                    .map(|corner| corner.split('/').next().unwrap().parse().unwrap())
                    .collect(),
            ),
            _ => {}
        }
    }
    (vertices, normals, faces)
}

/// A one-triangle mesh with the right angle at the origin and legs of
/// [`CUBE_EDGE`] along +X and +Y, in the role `of`.
pub(crate) fn triangle_mesh(
    id: &str,
    of: cadmpeg_ir::tessellation::Meshed,
) -> cadmpeg_ir::tessellation::Tessellation {
    use cadmpeg_ir::math::Point3;
    cadmpeg_ir::tessellation::Tessellation::new(
        id.try_into().expect("a tessellation id"),
        cadmpeg_ir::tessellation::TessellationMesh::List {
            vertices: vec![
                Point3::new(0.0, 0.0, 0.0),
                Point3::new(CUBE_EDGE, 0.0, 0.0),
                Point3::new(0.0, CUBE_EDGE, 0.0),
            ],
            triangles: vec![[0, 1, 2]],
        },
        Vec::new(),
    )
    .expect("a valid mesh")
    .with_of(of)
}
