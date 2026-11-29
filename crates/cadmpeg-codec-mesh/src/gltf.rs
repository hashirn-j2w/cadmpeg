// SPDX-License-Identifier: Apache-2.0
//! glTF 2.0: a GLB container or a JSON document with an embedded buffer.
//!
//! Each scene node becomes a node, and each mesh a mesh of one primitive for
//! each colour. Positions and normals are binary32 `VEC3` accessors, indices
//! `UNSIGNED_INT` scalars. A root node turns the model's millimetres and up
//! axis to the metres and +Y up that glTF states; vertices keep model
//! coordinates.

pub(crate) mod registry_ids;

use base64::{engine::general_purpose::STANDARD, Engine as _};
use cadmpeg_core::convert::f32_from_f64;
use cadmpeg_core::CodecError;
use cadmpeg_ir::math::Vector3;
use cadmpeg_ir::report::loss::LossNote;
use cadmpeg_ir::topology::Color;
use cadmpeg_ir::transform::Transform;
use cadmpeg_ir::up_axis::UpAxis;
use serde_json::Value;

use crate::loss::MeshLossCode;
use crate::scene::{MeshFormat, Primitive, Scene};

/// GLB header magic, `glTF`.
const GLB_MAGIC: u32 = 0x4654_6C67;
const GLB_VERSION: u32 = 2;
/// GLB chunk type of the JSON chunk, `JSON`.
const CHUNK_JSON: u32 = 0x4E4F_534A;
/// GLB chunk type of the binary chunk, `BIN\0`.
const CHUNK_BIN: u32 = 0x004E_4942;
/// Bytes of the GLB header and of a chunk header.
const GLB_HEADER: usize = 12;
const CHUNK_HEADER: usize = 8;
/// Largest buffer this writer fills, so that the binary chunk length stays
/// within its `u32` field.
// resource-cap: MAX_BUFFER = N
const MAX_BUFFER: usize = 1 << 31;
/// `bufferView.target` of vertex attributes and of indices.
const ARRAY_BUFFER: u32 = 34_962;
const ELEMENT_ARRAY_BUFFER: u32 = 34_963;
/// `accessor.componentType` of binary32 floats and of `u32` integers.
const FLOAT: u32 = 5_126;
const UNSIGNED_INT: u32 = 5_125;
/// Metres per millimetre.
const METRES_PER_MILLIMETRE: f64 = 1e-3;

/// The glTF file of `scene`: a GLB container where `binary`, else a JSON
/// document whose buffer is a base64 data URI. Also returns the losses of
/// the primitives past the binary32 or buffer range.
///
/// # Errors
///
/// Returns [`CodecError::InvalidInput`] where the GLB container would pass
/// the 4 GiB its length field states.
pub(crate) fn write(scene: &Scene, binary: bool) -> Result<(Vec<u8>, Vec<LossNote>), CodecError> {
    let mut out = Document::default();
    let meshes: Vec<Option<usize>> = scene
        .meshes
        .iter()
        .map(|mesh| {
            let primitives: Vec<Value> = mesh
                .primitives
                .iter()
                .filter_map(|primitive| out.primitive(primitive, &mesh.name))
                .collect();
            (!primitives.is_empty()).then(|| {
                out.meshes.push(cadmpeg_core::json!({
                    "name": mesh.name.as_str(),
                    "primitives": primitives,
                }));
                out.meshes.len() - 1
            })
        })
        .collect();
    let mut nodes: Vec<Value> = scene
        .nodes
        .iter()
        .map(|node| {
            let mut value = cadmpeg_core::json!({});
            if let Some(name) = &node.name {
                value["name"] = Value::from(name.as_str());
            }
            if let Some(transform) = node
                .transform
                .filter(|transform| *transform != Transform::identity())
            {
                value["matrix"] = Value::from(column_major(transform).to_vec());
            }
            if let Some(mesh) = node
                .mesh
                .and_then(|mesh| meshes.get(mesh).copied().flatten())
            {
                value["mesh"] = Value::from(mesh);
            }
            if !node.children.is_empty() {
                value["children"] = Value::from(node.children.clone());
            }
            value
        })
        .collect();
    let root = nodes.len();
    let mut frame = cadmpeg_core::json!({
        "name": "cadmpeg",
        "matrix": column_major(crate::frame(METRES_PER_MILLIMETRE, scene.up_axis, UpAxis::Y)).to_vec(),
    });
    if !scene.roots.is_empty() {
        frame["children"] = Value::from(scene.roots.clone());
    }
    nodes.push(frame);
    let mut document = cadmpeg_core::json!({
        "asset": { "version": "2.0", "generator": "cadmpeg" },
        "scene": 0,
        "scenes": [{ "nodes": [root] }],
        "nodes": nodes,
    });
    let Document {
        buffer,
        views,
        accessors,
        meshes,
        materials,
        past_range,
    } = out;
    if !meshes.is_empty() {
        document["meshes"] = Value::from(meshes);
        document["accessors"] = Value::from(accessors);
        document["bufferViews"] = Value::from(views);
    }
    if !materials.is_empty() {
        document["materials"] = Value::from(materials.iter().map(material).collect::<Vec<_>>());
    }
    if !buffer.is_empty() {
        let mut entry = cadmpeg_core::json!({ "byteLength": buffer.len() });
        if !binary {
            entry["uri"] = Value::from(format!(
                "data:application/octet-stream;base64,{}",
                STANDARD.encode(&buffer)
            ));
        }
        document["buffers"] = cadmpeg_core::json!([entry]);
    }
    let mut losses = Vec::new();
    if !past_range.is_empty() {
        losses.push(MeshLossCode::MeshPastRange.note(
            MeshFormat::Gltf,
            format!(
                "{} primitives pass the binary32 or buffer range and were not written: {}",
                past_range.len(),
                past_range.join("; ")
            ),
        ));
    }
    let json = document.to_string().into_bytes();
    let bytes = if binary { glb(json, &buffer)? } else { json };
    Ok((bytes, losses))
}

/// The arrays of a glTF document that primitives fill.
#[derive(Default)]
struct Document {
    buffer: Vec<u8>,
    views: Vec<Value>,
    accessors: Vec<Value>,
    meshes: Vec<Value>,
    /// One material for each distinct colour.
    materials: Vec<Color>,
    past_range: Vec<String>,
}

impl Document {
    /// The primitive object of `primitive`, with its accessors and buffer
    /// views appended. `None`, and nothing appended, where it holds no
    /// triangle or passes the binary32 or buffer range.
    fn primitive(&mut self, primitive: &Primitive, mesh: &str) -> Option<Value> {
        if primitive.triangles.is_empty() {
            return None;
        }
        let Some(data) = PrimitiveData::new(primitive) else {
            self.past_range.push(mesh.to_owned());
            return None;
        };
        let fits = self
            .buffer
            .len()
            .checked_add(data.byte_length())
            .is_some_and(|end| end <= MAX_BUFFER);
        if !fits {
            self.past_range.push(mesh.to_owned());
            return None;
        }
        let count = data.positions.len();
        let (low, high) = bounds(&data.positions);
        let position = self.accessor(
            floats(&data.positions),
            ARRAY_BUFFER,
            cadmpeg_core::json!({
                "componentType": FLOAT,
                "count": count,
                "type": "VEC3",
                "min": low.map(f64::from).to_vec(),
                "max": high.map(f64::from).to_vec(),
            }),
        );
        let mut attributes = cadmpeg_core::json!({ "POSITION": position });
        if let Some(normals) = &data.normals {
            attributes["NORMAL"] = Value::from(self.accessor(
                floats(normals),
                ARRAY_BUFFER,
                cadmpeg_core::json!({ "componentType": FLOAT, "count": count, "type": "VEC3" }),
            ));
        }
        let indices: Vec<u8> = primitive
            .triangles
            .iter()
            .flatten()
            .flat_map(|index| index.to_le_bytes())
            .collect();
        let corners = primitive.triangles.len() * 3;
        let indices = self.accessor(
            indices,
            ELEMENT_ARRAY_BUFFER,
            cadmpeg_core::json!({ "componentType": UNSIGNED_INT, "count": corners, "type": "SCALAR" }),
        );
        let mut value = cadmpeg_core::json!({
            "attributes": attributes,
            "indices": indices,
            "mode": 4,
        });
        if let Some(color) = primitive.color {
            let index = match self.materials.iter().position(|known| *known == color) {
                Some(index) => index,
                None => {
                    self.materials.push(color);
                    self.materials.len() - 1
                }
            };
            value["material"] = Value::from(index);
        }
        Some(value)
    }

    /// Appends `bytes` as a buffer view of `target` and `accessor` as an
    /// accessor of it; returns the accessor index.
    fn accessor(&mut self, bytes: Vec<u8>, target: u32, mut accessor: Value) -> usize {
        let view = self.views.len();
        self.views.push(cadmpeg_core::json!({
            "buffer": 0,
            "byteOffset": self.buffer.len(),
            "byteLength": bytes.len(),
            "target": target,
        }));
        self.buffer.extend(bytes);
        accessor["bufferView"] = Value::from(view);
        self.accessors.push(accessor);
        self.accessors.len() - 1
    }
}

/// The binary32 vertex data of a primitive.
struct PrimitiveData {
    positions: Vec<[f32; 3]>,
    normals: Option<Vec<[f32; 3]>>,
    triangles: usize,
}

impl PrimitiveData {
    /// `None` where a coordinate passes the binary32 range.
    fn new(primitive: &Primitive) -> Option<Self> {
        let positions = primitive
            .positions
            .iter()
            .map(|point| binary32(point.x, point.y, point.z))
            .collect::<Option<Vec<_>>>()?;
        let normals = primitive
            .normals
            .as_ref()
            .filter(|normals| normals.len() == positions.len())
            .and_then(|normals| {
                normals
                    .iter()
                    .map(|normal: &Vector3| binary32(normal.x, normal.y, normal.z))
                    .collect::<Option<Vec<_>>>()
            });
        Some(Self {
            positions,
            normals,
            triangles: primitive.triangles.len(),
        })
    }

    /// Bytes of the positions, normals, and indices: 4-byte components, so
    /// each view starts 4-byte aligned.
    fn byte_length(&self) -> usize {
        let vertices = self.positions.len() * 12;
        let normals = self
            .normals
            .as_ref()
            .map_or(0, |normals| normals.len() * 12);
        vertices + normals + self.triangles * 12
    }
}

fn binary32(x: f64, y: f64, z: f64) -> Option<[f32; 3]> {
    Some([f32_from_f64(x)?, f32_from_f64(y)?, f32_from_f64(z)?])
}

fn floats(values: &[[f32; 3]]) -> Vec<u8> {
    values
        .iter()
        .flatten()
        .flat_map(|value| value.to_le_bytes())
        .collect()
}

/// The componentwise least and greatest of `positions`, which is not empty.
fn bounds(positions: &[[f32; 3]]) -> ([f32; 3], [f32; 3]) {
    let mut low = [f32::INFINITY; 3];
    let mut high = [f32::NEG_INFINITY; 3];
    for position in positions {
        for axis in 0..3 {
            low[axis] = low[axis].min(position[axis]);
            high[axis] = high[axis].max(position[axis]);
        }
    }
    (low, high)
}

/// The 4×4 matrix of `transform` in glTF's column-major order.
fn column_major(transform: Transform) -> [f64; 16] {
    let rows = transform.rows();
    std::array::from_fn(|index| rows[index % 4][index / 4])
}

/// The metallic-roughness material of `color`: a dielectric of full
/// roughness, blended where the colour is not opaque.
fn material(color: &Color) -> Value {
    let factor = [color.r, color.g, color.b, color.a].map(cadmpeg_ir::scalar::Fraction::get);
    let mut value = cadmpeg_core::json!({
        "pbrMetallicRoughness": {
            "baseColorFactor": factor.to_vec(),
            "metallicFactor": 0.0,
            "roughnessFactor": 1.0,
        },
    });
    if factor[3] < 1.0 {
        value["alphaMode"] = Value::from("BLEND");
    }
    value
}

/// The GLB container of the JSON chunk `json` and the binary chunk
/// `buffer`. Each chunk is padded to a 4-byte boundary, the JSON chunk with
/// spaces and the binary chunk with zeros. An empty buffer has no chunk.
fn glb(mut json: Vec<u8>, buffer: &[u8]) -> Result<Vec<u8>, CodecError> {
    pad(&mut json, b' ');
    let mut binary = buffer.to_vec();
    pad(&mut binary, 0);
    let chunks: Vec<(u32, &[u8])> = [
        (CHUNK_JSON, json.as_slice()),
        (CHUNK_BIN, binary.as_slice()),
    ]
    .into_iter()
    .filter(|(_, chunk)| !chunk.is_empty())
    .collect();
    let length = chunks
        .iter()
        .try_fold(GLB_HEADER, |length, (_, chunk)| {
            length.checked_add(CHUNK_HEADER)?.checked_add(chunk.len())
        })
        .and_then(|length| u32::try_from(length).ok());
    let Some(length) = length else {
        return Err(CodecError::InvalidInput(
            "the GLB container passes the 4 GiB its length field states".to_owned(),
        ));
    };
    let mut out = Vec::new();
    for word in [GLB_MAGIC, GLB_VERSION, length] {
        out.extend_from_slice(&word.to_le_bytes());
    }
    for (kind, chunk) in chunks {
        let Ok(size) = u32::try_from(chunk.len()) else {
            return Err(CodecError::InvalidInput(
                "a GLB chunk passes the 4 GiB its length field states".to_owned(),
            ));
        };
        out.extend_from_slice(&size.to_le_bytes());
        out.extend_from_slice(&kind.to_le_bytes());
        out.extend_from_slice(chunk);
    }
    Ok(out)
}

fn pad(bytes: &mut Vec<u8>, fill: u8) {
    while !bytes.len().is_multiple_of(4) {
        bytes.push(fill);
    }
}
