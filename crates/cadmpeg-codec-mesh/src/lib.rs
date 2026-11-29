// SPDX-License-Identifier: Apache-2.0
//! Encode cadmpeg documents as triangle meshes: glTF 2.0, Wavefront OBJ, and
//! STL.
//!
//! Each writer reads the same scene. A body's faces become triangles through
//! [`cadmpeg_tessellate::Tessellator`], under a chord and an angle limit that
//! [`SceneOptions`](cadmpeg_ir::codec::write::SceneOptions) can state. Mesh
//! bodies become meshes of their own; display meshes become meshes where
//! the geometry they show gives no triangles. Occurrences place the meshes.
//! [`GltfCodec`] writes the placements as a node tree; [`ObjCodec`] and
//! [`StlCodec`] write each placement in world coordinates. No writer reads
//! back its output: the formats are written only.

mod gltf;
mod loss;
mod obj;
mod scene;
mod stl;

use cadmpeg_core::decode::{DecodeContext, DecodeDepth};
use cadmpeg_core::target::TargetDescriptor;
use cadmpeg_core::CodecError;
use cadmpeg_ir::codec::write::{
    target::{Catalog, ResolvedWrite},
    ArenaCoverage, ArenaDisposition, ArenaDispositions, Consumption, DesignArenaDispositions,
    EncodeInput, EncoderBackend, ExportBody, NativeDispositions, WritePath,
};
use cadmpeg_ir::codec::FormatId;
use cadmpeg_ir::report::loss::LossNote;
use cadmpeg_ir::transform::Transform;
use cadmpeg_ir::up_axis::UpAxis;

use crate::loss::MeshLossCode;
use crate::scene::{MeshFormat, Scene};

/// The glTF targets: a GLB binary container, then a JSON document with an
/// embedded buffer.
const GLTF_TARGETS: &[TargetDescriptor] = &[
    TargetDescriptor {
        id: gltf::registry_ids::GLTF_GLB_2_0,
        aliases: &[],
    },
    TargetDescriptor {
        id: gltf::registry_ids::GLTF_JSON_2_0,
        aliases: &[],
    },
];

const OBJ_TARGETS: &[TargetDescriptor] = &[TargetDescriptor {
    id: obj::registry_ids::OBJ_TEXT,
    aliases: &["text"],
}];

/// The STL targets: binary, then ASCII.
const STL_TARGETS: &[TargetDescriptor] = &[
    TargetDescriptor {
        id: stl::registry_ids::STL_BINARY,
        aliases: &["binary"],
    },
    TargetDescriptor {
        id: stl::registry_ids::STL_ASCII,
        aliases: &["ascii"],
    },
];

/// Encoder for glTF 2.0.
#[derive(Debug, Default, Clone, Copy)]
pub struct GltfCodec;

/// Encoder for Wavefront OBJ.
#[derive(Debug, Default, Clone, Copy)]
pub struct ObjCodec;

/// Encoder for STL.
#[derive(Debug, Default, Clone, Copy)]
pub struct StlCodec;

impl EncoderBackend for GltfCodec {
    const FORMAT: FormatId = FormatId::new(gltf::registry_ids::FORMAT);
    const NAME: &'static str = "glTF";
    /// Reads topology, geometry, tessellations, appearances, and placements.
    const REQUEST: DecodeDepth = DecodeDepth::Geometry;
    const REUSES_SOURCE: bool = false;
    type Target = Catalog;
    const TARGET: Catalog = Catalog::new(GLTF_TARGETS, Some(0));

    fn plan_resolved(
        &self,
        ctx: &DecodeContext<'_>,
        input: EncodeInput<'_>,
        target: ResolvedWrite<'_>,
    ) -> Result<ExportBody, CodecError> {
        let binary = !target
            .synthesized_row()
            .is_some_and(|(_, entry)| entry.id == gltf::registry_ids::GLTF_JSON_2_0);
        export(ctx, input, MeshFormat::Gltf, |scene| {
            let (bytes, mut losses) = gltf::write(scene, binary)?;
            losses.push(MeshLossCode::VertexPrecision.note(
                MeshFormat::Gltf,
                "positions and normals were written as binary32 values",
            ));
            let container = if binary {
                "GLB"
            } else {
                "JSON with an embedded buffer"
            };
            let note = format!("glTF 2.0 {container}, metre units, +Y up");
            Ok((bytes, losses, note))
        })
    }
}

impl EncoderBackend for ObjCodec {
    const FORMAT: FormatId = FormatId::new(obj::registry_ids::FORMAT);
    const NAME: &'static str = "OBJ";
    /// Reads topology, geometry, tessellations, and placements.
    const REQUEST: DecodeDepth = DecodeDepth::Geometry;
    const REUSES_SOURCE: bool = false;
    type Target = Catalog;
    const TARGET: Catalog = Catalog::new(OBJ_TARGETS, Some(0));

    fn plan_resolved(
        &self,
        ctx: &DecodeContext<'_>,
        input: EncodeInput<'_>,
        _target: ResolvedWrite<'_>,
    ) -> Result<ExportBody, CodecError> {
        let frame = Frame::flat(input.ir.up_axis, input.scene);
        export(ctx, input, MeshFormat::Obj, |scene| {
            let (bytes, losses) = obj::write(scene, frame.transform);
            Ok((bytes, losses, format!("Wavefront OBJ text, {}", frame.note)))
        })
    }
}

impl EncoderBackend for StlCodec {
    const FORMAT: FormatId = FormatId::new(stl::registry_ids::FORMAT);
    const NAME: &'static str = "STL";
    /// Reads topology, geometry, tessellations, and placements.
    const REQUEST: DecodeDepth = DecodeDepth::Geometry;
    const REUSES_SOURCE: bool = false;
    type Target = Catalog;
    const TARGET: Catalog = Catalog::new(STL_TARGETS, Some(0));

    fn plan_resolved(
        &self,
        ctx: &DecodeContext<'_>,
        input: EncodeInput<'_>,
        target: ResolvedWrite<'_>,
    ) -> Result<ExportBody, CodecError> {
        let ascii = target
            .synthesized_row()
            .is_some_and(|(_, entry)| entry.id == stl::registry_ids::STL_ASCII);
        let frame = Frame::flat(input.ir.up_axis, input.scene);
        export(ctx, input, MeshFormat::Stl, |scene| {
            let (bytes, losses) = stl::write(scene, frame.transform, ascii)?;
            let encoding = if ascii { "ASCII" } else { "binary" };
            Ok((bytes, losses, format!("{encoding} STL, {}", frame.note)))
        })
    }
}

/// The transform from model coordinates to the coordinates of an OBJ or STL
/// file, and its note.
struct Frame {
    transform: Transform,
    note: String,
}

impl Frame {
    /// Millimetres in the model's axes, or the unit and up axis that `scene`
    /// selects.
    fn flat(model: Option<UpAxis>, scene: cadmpeg_ir::codec::write::SceneOptions) -> Self {
        let model = model.unwrap_or(UpAxis::Z);
        let up = scene.up_axis.unwrap_or(model);
        let metres = scene
            .meters_per_unit
            .map(cadmpeg_ir::scalar::PositiveReal::get);
        let scale = metres.map_or(1.0, |metres| 1.0 / (metres * MILLIMETRES_PER_METRE));
        let unit = metres.map_or_else(
            || "millimetre units".to_owned(),
            |metres| format!("{metres} metres per unit"),
        );
        let axis = match up {
            UpAxis::Y => "+Y",
            UpAxis::Z => "+Z",
        };
        Self {
            transform: frame(scale, model, up),
            note: format!("{unit}, {axis} up"),
        }
    }
}

/// Millimetres per metre.
const MILLIMETRES_PER_METRE: f64 = 1000.0;

/// The transform that scales model coordinates by `scale` and turns the
/// `model` up axis to `up`.
fn frame(scale: f64, model: UpAxis, up: UpAxis) -> Transform {
    let rows = match (model, up) {
        (UpAxis::Z, UpAxis::Y) => [[1.0, 0.0, 0.0], [0.0, 0.0, 1.0], [0.0, -1.0, 0.0]],
        (UpAxis::Y, UpAxis::Z) => [[1.0, 0.0, 0.0], [0.0, 0.0, -1.0], [0.0, 1.0, 0.0]],
        _ => [[1.0, 0.0, 0.0], [0.0, 1.0, 0.0], [0.0, 0.0, 1.0]],
    };
    Transform::affine(rows.map(|[x, y, z]| [x * scale, y * scale, z * scale, 0.0]))
        .unwrap_or_else(Transform::identity)
}

/// What each writer does with each model arena.
///
/// Topology, geometry carriers, products, occurrences, and tessellations are
/// `Reported`: the scene charges a loss for each record it leaves out. A
/// glTF write reports appearances; OBJ and STL hold none.
const fn coverage(format: MeshFormat) -> ArenaDispositions {
    use ArenaDisposition::{Ignored, Omitted, Reported};
    let appearances = match format {
        MeshFormat::Gltf => Reported,
        MeshFormat::Obj | MeshFormat::Stl => Omitted,
    };
    ArenaDispositions {
        bodies: Reported,
        regions: Reported,
        shells: Reported,
        faces: Reported,
        loops: Reported,
        coedges: Reported,
        edges: Reported,
        vertices: Reported,
        points: Reported,
        surfaces: Reported,
        curves: Reported,
        subds: Omitted,
        pcurves: Reported,
        procedural_surfaces: Omitted,
        procedural_curves: Omitted,
        assets: Omitted,
        features: Omitted,
        feature_input_topologies: Omitted,
        feature_result_topologies: Omitted,
        configurations: Omitted,
        parameters: Omitted,
        sketches: Omitted,
        sketch_entities: Omitted,
        sketch_constraints: Omitted,
        spatial_sketches: Omitted,
        spatial_sketch_entities: Omitted,
        spatial_sketch_constraints: Omitted,
        spreadsheets: Omitted,
        product_definitions: Reported,
        occurrences: Reported,
        assembly_joints: Omitted,
        drawings: Omitted,
        semantic_annotations: Omitted,
        presentation_documents: Omitted,
        view_presentations: Omitted,
        tessellations: Reported,
        point_clouds: Omitted,
        history_bodies: Ignored,
        appearances,
        appearance_bindings: appearances,
        attributes: Omitted,
        pmi: Omitted,
        presentation_layers: Omitted,
        physical_materials: Omitted,
        mass_properties: Omitted,
        rigid_bodies: Omitted,
        colliders: Omitted,
        articulations: Omitted,
        physics_scenes: Omitted,
        solver_settings: Omitted,
        declared_measures: Omitted,
        design: DesignArenaDispositions::uniform(Omitted),
    }
}

/// Plans a write of `format` in the encode session `ctx`: builds the scene,
/// and `serialize` gives the bytes, the format's own losses, and the note.
///
/// # Errors
///
/// Returns [`CodecError::ResourceLimit`] where the session refuses during
/// the write, the tessellation of a face included, and the error of
/// `serialize`.
fn export(
    ctx: &DecodeContext<'_>,
    input: EncodeInput<'_>,
    format: MeshFormat,
    serialize: impl FnOnce(&Scene) -> Result<(Vec<u8>, Vec<LossNote>, String), CodecError>,
) -> Result<ExportBody, CodecError> {
    let cageless = cadmpeg_ir::codec::write::without_cage_bodies(input.ir);
    let written = cageless.as_ref().unwrap_or(input.ir);
    let (scene, mut losses) = scene::build(ctx, written, input.scene, format);
    if let Some(limit) = ctx.resource_refusal() {
        return Err(CodecError::ResourceLimit(limit));
    }
    if format != MeshFormat::Gltf && scene.has_color() {
        losses.push(MeshLossCode::ColorNotWritten.note(
            format,
            format!(
                "{} holds no colour; body and face colours were not written",
                format.name()
            ),
        ));
    }
    if format == MeshFormat::Gltf {
        let reduced = written
            .model
            .appearances
            .iter()
            .filter(|appearance| {
                !appearance.properties.is_empty() || !appearance.textures.is_empty()
            })
            .count();
        if reduced > 0 {
            losses.push(MeshLossCode::AppearanceReduced.note(
                format,
                format!(
                    "{reduced} appearances state properties or textures; only their base \
                     colour was written"
                ),
            ));
        }
    }
    if !scene.has_triangles() {
        losses.push(cadmpeg_ir::codec::write::output_empty(format!(
            "the written {} file holds no triangle: the document states no face that meshes \
             and no mesh",
            format.name()
        )));
    }
    let (bytes, own, note) = serialize(&scene)?;
    losses.extend(own);
    Ok(ExportBody {
        bytes,
        synthesis_cause: None,
        census: cadmpeg_ir::report::export::EntityCensus {
            basis: cadmpeg_ir::report::export::CensusBasis::IrArenas,
            counts: written.census(),
        },
        write_path: WritePath::Synthesized {
            consumption: Consumption::NotConsumed,
        },
        coverage: ArenaCoverage::Declared(coverage(format)),
        native: NativeDispositions::dropped("which a mesh writer does not write"),
        losses,
        notes: vec![note],
        written_row: None,
        annotations: None,
    })
}

#[cfg(test)]
mod integration_tests;
#[cfg(test)]
pub(crate) mod test_support;
