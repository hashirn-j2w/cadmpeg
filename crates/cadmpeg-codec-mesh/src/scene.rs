// SPDX-License-Identifier: Apache-2.0
//! The scene of a mesh write: triangle meshes and the node tree that places
//! them.
//!
//! [`build`] reads a document as a display shows it. A body becomes one mesh:
//! the triangles that [`Tessellator`] gives its faces, one primitive for each
//! colour, or the body's display meshes where no face meshes. A mesh body of
//! a definition becomes a mesh of its own. The display meshes of a definition
//! become meshes where its bodies and mesh bodies give no triangles. A mesh
//! that several placements share is one mesh that several nodes name. Node
//! transforms are the occurrence and body transforms, in millimetres and in
//! the model's axes; each writer states the unit and axis of its output.

mod limits;

use std::collections::{BTreeMap, BTreeSet};

use cadmpeg_core::decode::DecodeContext;
use cadmpeg_ir::appearance::AppearanceTarget;
use cadmpeg_ir::ids::{BodyId, OccurrenceId, ProductDefinitionId};
use cadmpeg_ir::index::{ModelIndex, StandardIndex};
use cadmpeg_ir::math::{Point3, Vector3};
use cadmpeg_ir::products::{Occurrence, ProductDefinition, Storage};
use cadmpeg_ir::report::loss::{LossNamespace, LossNote};
use cadmpeg_ir::tessellation::{Meshed, Tessellation};
use cadmpeg_ir::topology::{Body, Color, Face};
use cadmpeg_ir::transform::Transform;
use cadmpeg_ir::up_axis::UpAxis;
use cadmpeg_ir::CadIr;
use cadmpeg_tessellate::{FaceMesh, Tessellator};

use crate::loss::MeshLossCode;

/// The output format of a write.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub(crate) enum MeshFormat {
    Gltf,
    Obj,
    Stl,
}

impl MeshFormat {
    /// The loss namespace, the format id.
    pub(crate) const fn namespace(self) -> LossNamespace<'static> {
        match self {
            Self::Gltf => cadmpeg_ir::loss_namespace!("gltf"),
            Self::Obj => cadmpeg_ir::loss_namespace!("obj"),
            Self::Stl => cadmpeg_ir::loss_namespace!("stl"),
        }
    }

    /// The format's name in loss messages.
    pub(crate) const fn name(self) -> &'static str {
        match self {
            Self::Gltf => "glTF",
            Self::Obj => "OBJ",
            Self::Stl => "STL",
        }
    }
}

/// Triangles of one colour, in the coordinates of the node that names their
/// mesh.
#[derive(Debug, Clone, PartialEq)]
pub(crate) struct Primitive {
    pub(crate) positions: Vec<Point3>,
    /// One unit normal for each position, or none.
    pub(crate) normals: Option<Vec<Vector3>>,
    /// Counterclockwise about the outward normal.
    pub(crate) triangles: Vec<[u32; 3]>,
    pub(crate) color: Option<Color>,
}

/// The primitives of one body or one stored mesh.
#[derive(Debug, Clone, PartialEq)]
pub(crate) struct Mesh {
    pub(crate) name: String,
    pub(crate) primitives: Vec<Primitive>,
}

/// One node of the placement tree.
#[derive(Debug, Clone, PartialEq)]
pub(crate) struct Node {
    pub(crate) name: Option<String>,
    /// The placement in the parent node's coordinates, in millimetres.
    pub(crate) transform: Option<Transform>,
    pub(crate) mesh: Option<usize>,
    pub(crate) children: Vec<usize>,
}

/// Meshes and the node tree that places them.
#[derive(Debug, Clone, PartialEq)]
pub(crate) struct Scene {
    pub(crate) meshes: Vec<Mesh>,
    pub(crate) nodes: Vec<Node>,
    pub(crate) roots: Vec<usize>,
    /// The up axis of the model.
    pub(crate) up_axis: UpAxis,
}

/// One placement of a mesh: the mesh and the composed transform of the nodes
/// above it.
pub(crate) struct Placement<'scene> {
    pub(crate) mesh: &'scene Mesh,
    pub(crate) transform: Transform,
}

impl Scene {
    /// Each placement of each mesh under `root`, depth first from the roots,
    /// and the names of the nodes whose composed transform leaves the finite
    /// range.
    pub(crate) fn placements(&self, root: Transform) -> (Vec<Placement<'_>>, Vec<String>) {
        let mut placements = Vec::new();
        let mut past_range = Vec::new();
        let mut pending: Vec<(usize, Transform)> = self
            .roots
            .iter()
            .rev()
            .map(|index| (*index, root))
            .collect();
        while let Some((index, parent)) = pending.pop() {
            let Some(node) = self.nodes.get(index) else {
                continue;
            };
            let transform = match node.transform {
                Some(own) => match parent.compose(own) {
                    Ok(transform) => transform,
                    Err(_) => {
                        past_range.push(node.name.clone().unwrap_or_else(|| format!("#{index}")));
                        continue;
                    }
                },
                None => parent,
            };
            if let Some(mesh) = node.mesh.and_then(|mesh| self.meshes.get(mesh)) {
                placements.push(Placement { mesh, transform });
            }
            pending.extend(node.children.iter().rev().map(|child| (*child, transform)));
        }
        (placements, past_range)
    }

    /// Whether a primitive states a colour.
    pub(crate) fn has_color(&self) -> bool {
        self.meshes
            .iter()
            .flat_map(|mesh| &mesh.primitives)
            .any(|primitive| primitive.color.is_some())
    }

    /// Whether a mesh holds a triangle.
    pub(crate) fn has_triangles(&self) -> bool {
        self.meshes
            .iter()
            .flat_map(|mesh| &mesh.primitives)
            .any(|primitive| !primitive.triangles.is_empty())
    }
}

/// The scene of `ir` and the losses of what it leaves out, tessellated in the
/// write session `ctx` under the limits of `options`.
pub(crate) fn build(
    ctx: &DecodeContext<'_>,
    ir: &CadIr,
    options: cadmpeg_ir::codec::write::SceneOptions,
    format: MeshFormat,
) -> (Scene, Vec<LossNote>) {
    let mut builder = Builder::new(ctx, ir, options);
    builder.roots();
    builder.finish(format)
}

/// What one definition shows: a mesh and the body transform that places it
/// in the definition.
#[derive(Debug, Clone, Copy)]
struct Content {
    mesh: usize,
    transform: Option<Transform>,
}

/// Records no node carries, for the losses.
#[derive(Default)]
struct Unwritten {
    /// Bodies whose faces became triangles.
    tessellated: usize,
    /// Faces that did not mesh, with the reason.
    faces: Vec<String>,
    unresolved: Vec<String>,
    hidden: Vec<String>,
    overrides: Vec<String>,
    cycles: Vec<String>,
    external: Vec<String>,
    channels: Vec<String>,
    past_range: Vec<String>,
}

struct Builder<'ir> {
    ir: &'ir CadIr,
    index: ModelIndex<'ir>,
    tessellator: Tessellator<'ir>,
    chord: Option<f64>,
    angle: Option<f64>,
    occurrences: BTreeMap<&'ir OccurrenceId, &'ir Occurrence>,
    definitions: BTreeMap<&'ir ProductDefinitionId, &'ir ProductDefinition>,
    /// The base colour of the appearance bound to each body, face, and
    /// tessellation id.
    colors: BTreeMap<String, Color>,
    body_displays: BTreeMap<&'ir BodyId, Vec<&'ir Tessellation>>,
    mesh_bodies: BTreeMap<&'ir ProductDefinitionId, Vec<&'ir Tessellation>>,
    definition_displays: BTreeMap<&'ir ProductDefinitionId, Vec<&'ir Tessellation>>,
    body_meshes: BTreeMap<&'ir BodyId, Option<Content>>,
    stored_meshes: BTreeMap<&'ir str, Option<usize>>,
    contents: BTreeMap<&'ir ProductDefinitionId, Vec<Content>>,
    /// Tessellations a mesh carries.
    written: BTreeSet<&'ir str>,
    scene: Scene,
    unwritten: Unwritten,
}

impl<'ir> Builder<'ir> {
    fn new(
        ctx: &'ir DecodeContext<'ir>,
        ir: &'ir CadIr,
        options: cadmpeg_ir::codec::write::SceneOptions,
    ) -> Self {
        let base_colors: BTreeMap<&str, Color> = ir
            .model
            .appearances
            .iter()
            .filter_map(|appearance| Some((appearance.id.as_str(), appearance.base_color?)))
            .collect();
        let mut colors = BTreeMap::new();
        for binding in &ir.model.appearance_bindings {
            let key = match &binding.target.entity {
                AppearanceTarget::Body(id) => id.to_string(),
                AppearanceTarget::Face(id) => id.to_string(),
                AppearanceTarget::Tessellation(id) => id.to_string(),
                _ => continue,
            };
            if let Some(color) = base_colors.get(binding.appearance.as_str()) {
                colors.entry(key).or_insert(*color);
            }
        }
        let mut body_displays: BTreeMap<_, Vec<_>> = BTreeMap::new();
        let mut mesh_bodies: BTreeMap<_, Vec<_>> = BTreeMap::new();
        let mut definition_displays: BTreeMap<_, Vec<_>> = BTreeMap::new();
        for mesh in &ir.model.tessellations {
            match &mesh.of {
                Meshed::Body { body, .. } => body_displays.entry(body).or_default().push(mesh),
                Meshed::Definition { definition, .. } => {
                    mesh_bodies.entry(definition).or_default().push(mesh);
                }
                Meshed::Display { definition } => {
                    definition_displays
                        .entry(definition)
                        .or_default()
                        .push(mesh);
                }
                Meshed::Pmi { .. } | Meshed::Unresolved => {}
            }
        }
        Self {
            ir,
            index: ModelIndex::new_model_only(ir),
            tessellator: Tessellator::new(ir, cadmpeg_tessellate::Options::default())
                .within(cadmpeg_ir::eval::admission::EvaluationAdmission::Write(ctx)),
            chord: options.chord.map(cadmpeg_ir::scalar::PositiveLength::get),
            angle: options.angle.map(cadmpeg_ir::scalar::PositiveAngle::get),
            occurrences: ir
                .model
                .occurrences
                .iter()
                .map(|occurrence| (&occurrence.id, occurrence))
                .collect(),
            definitions: ir
                .model
                .product_definitions
                .iter()
                .map(|definition| (&definition.id, definition))
                .collect(),
            colors,
            body_displays,
            mesh_bodies,
            definition_displays,
            body_meshes: BTreeMap::new(),
            stored_meshes: BTreeMap::new(),
            contents: BTreeMap::new(),
            written: BTreeSet::new(),
            scene: Scene {
                meshes: Vec::new(),
                nodes: Vec::new(),
                roots: Vec::new(),
                up_axis: ir.up_axis.unwrap_or(UpAxis::Z),
            },
            unwritten: Unwritten::default(),
        }
    }

    /// The root nodes: the root definition, each definition that nothing
    /// places, each body that no definition owns, and each mesh of
    /// unresolved role.
    fn roots(&mut self) {
        let definitions = &self.ir.model.product_definitions;
        let mut stack = Vec::new();
        if let Some(root) = definitions.iter().find(|definition| definition.is_root()) {
            let name = definition_name(root);
            if let Some(node) = self.place(root, name, None, &mut stack) {
                self.scene.roots.push(node);
            }
        }
        for definition in cadmpeg_ir::products::unplaced_definitions(&self.ir.model) {
            let name = definition_name(definition);
            if let Some(node) = self.place(definition, name, None, &mut stack) {
                self.scene.roots.push(node);
            }
        }
        let owned: BTreeSet<&BodyId> = definitions
            .iter()
            .flat_map(|definition| &definition.bodies)
            .collect();
        for body in &self.ir.geometry.bodies {
            if owned.contains(&body.id) {
                continue;
            }
            if body.visible == Some(false) {
                self.unwritten.hidden.push(body.id.to_string());
                continue;
            }
            if let Some(content) = self.body(body) {
                let node = self.node(Node {
                    name: body.name.clone(),
                    transform: content.transform,
                    mesh: Some(content.mesh),
                    children: Vec::new(),
                });
                self.scene.roots.push(node);
            }
        }
        for mesh in &self.ir.model.tessellations {
            if !matches!(mesh.of, Meshed::Unresolved) {
                continue;
            }
            if let Some(index) = self.stored(mesh, None) {
                self.unwritten.unresolved.push(mesh.id.to_string());
                let node = self.node(Node {
                    name: None,
                    transform: None,
                    mesh: Some(index),
                    children: Vec::new(),
                });
                self.scene.roots.push(node);
            }
        }
    }

    fn node(&mut self, node: Node) -> usize {
        self.scene.nodes.push(node);
        self.scene.nodes.len() - 1
    }

    /// The node of `definition` placed at `transform`, with a child node for
    /// each mesh it shows and each occurrence it owns. A definition that
    /// shows nothing has no node. `stack` holds the definitions above.
    fn place(
        &mut self,
        definition: &'ir ProductDefinition,
        name: Option<String>,
        transform: Option<Transform>,
        stack: &mut Vec<&'ir ProductDefinitionId>,
    ) -> Option<usize> {
        if stack.contains(&&definition.id) {
            self.unwritten.cycles.push(definition.id.to_string());
            return None;
        }
        stack.push(&definition.id);
        let mut children = Vec::new();
        for content in self.content(definition) {
            let name = self
                .scene
                .meshes
                .get(content.mesh)
                .map(|mesh| mesh.name.clone());
            children.push(self.node(Node {
                name,
                transform: content.transform,
                mesh: Some(content.mesh),
                children: Vec::new(),
            }));
        }
        for id in &definition.occurrences {
            let Some(occurrence) = self.occurrences.get(id).copied() else {
                continue;
            };
            if occurrence.suppressed == Some(true) || occurrence.visible == Some(false) {
                self.unwritten.hidden.push(occurrence.id.to_string());
                continue;
            }
            if !occurrence.overrides.is_empty() {
                self.unwritten.overrides.push(occurrence.id.to_string());
            }
            let Some(prototype) = self.definitions.get(&occurrence.prototype).copied() else {
                continue;
            };
            let name = occurrence
                .name
                .clone()
                .or_else(|| definition_name(prototype));
            if let Some(child) = self.place(prototype, name, occurrence.transform, stack) {
                children.push(child);
            }
        }
        stack.pop();
        (!children.is_empty()).then(|| {
            self.node(Node {
                name,
                transform,
                mesh: None,
                children,
            })
        })
    }

    /// The meshes `definition` shows: its bodies and mesh bodies, or its
    /// display meshes where those give none.
    fn content(&mut self, definition: &'ir ProductDefinition) -> Vec<Content> {
        if let Some(content) = self.contents.get(&definition.id) {
            return content.clone();
        }
        if !definition.instance_bodies.is_empty() {
            self.unwritten.overrides.push(definition.id.to_string());
        }
        let mut content = Vec::new();
        for id in &definition.bodies {
            let Some(body) = self.index.bodies(id.as_str(), StandardIndex) else {
                continue;
            };
            if body.visible == Some(false) {
                self.unwritten.hidden.push(body.id.to_string());
                continue;
            }
            content.extend(self.body(body));
        }
        let mesh_bodies = self
            .mesh_bodies
            .get(&definition.id)
            .cloned()
            .unwrap_or_default();
        for mesh in mesh_bodies {
            if matches!(
                mesh.of,
                Meshed::Definition {
                    visible: Some(false),
                    ..
                }
            ) {
                self.unwritten.hidden.push(mesh.id.to_string());
                continue;
            }
            if let Some(index) = self.stored(mesh, None) {
                content.push(Content {
                    mesh: index,
                    transform: None,
                });
            }
        }
        if content.is_empty() {
            let displays = self
                .definition_displays
                .get(&definition.id)
                .cloned()
                .unwrap_or_default();
            for mesh in displays {
                if let Some(index) = self.stored(mesh, None) {
                    content.push(Content {
                        mesh: index,
                        transform: None,
                    });
                }
            }
        }
        if content.is_empty() && matches!(definition.storage, Storage::External(_)) {
            self.unwritten.external.push(definition.id.to_string());
        }
        self.contents.insert(&definition.id, content.clone());
        content
    }

    /// The mesh of `body` and its placement in the owning definition: its
    /// faces' triangles at the body transform, or, where no face meshes, its
    /// display meshes, which state definition coordinates. A body with
    /// neither has no mesh.
    fn body(&mut self, body: &'ir Body) -> Option<Content> {
        if let Some(mesh) = self.body_meshes.get(&body.id) {
            return *mesh;
        }
        let faces = self.faces(body);
        let mut primitives: Vec<Primitive> = Vec::new();
        let mut refused = Vec::new();
        if !faces.is_empty() {
            self.tessellator.set_options(limits::body_options(
                &self.index,
                body,
                self.chord,
                self.angle,
            ));
        }
        for face in faces {
            match self.tessellator.face(&face.id) {
                Ok(mesh) => {
                    let color = self.face_color(face, body);
                    if !append_face(&mut primitives, color, &mesh) {
                        self.unwritten.past_range.push(face.id.to_string());
                    }
                }
                Err(refusal) => refused.push(format!("{}: {refusal}", face.id)),
            }
        }
        let tessellated = !primitives.is_empty();
        if tessellated {
            self.unwritten.tessellated += 1;
            self.unwritten.faces.extend(refused);
        } else {
            let displays = self
                .body_displays
                .get(&body.id)
                .cloned()
                .unwrap_or_default();
            for mesh in displays {
                let color = self.body_color(body);
                if let Some(primitive) = self.primitive(mesh, color) {
                    self.written.insert(mesh.id.as_str());
                    primitives.push(primitive);
                }
            }
            if primitives.is_empty() {
                self.unwritten.faces.extend(refused);
            }
        }
        let mesh = (!primitives.is_empty()).then(|| {
            self.scene.meshes.push(Mesh {
                name: body.name.clone().unwrap_or_else(|| body.id.to_string()),
                primitives,
            });
            Content {
                mesh: self.scene.meshes.len() - 1,
                transform: if tessellated { body.transform } else { None },
            }
        });
        self.body_meshes.insert(&body.id, mesh);
        mesh
    }

    /// The faces of `body`, region by region and shell by shell, in arena
    /// order.
    fn faces(&self, body: &Body) -> Vec<&'ir Face> {
        let geometry = &self.ir.geometry;
        let mut shells = BTreeSet::new();
        let mut faces = Vec::new();
        for region in geometry.stated_body_regions(&body.id) {
            for shell in region.stated_shells() {
                if shells.insert(shell) {
                    faces.extend(geometry.stated_shell_faces(shell));
                }
            }
        }
        faces
    }

    /// The mesh of a stored tessellation, shared by every node that places
    /// it.
    fn stored(&mut self, mesh: &'ir Tessellation, color: Option<Color>) -> Option<usize> {
        if let Some(index) = self.stored_meshes.get(mesh.id.as_str()) {
            return *index;
        }
        let index = self.primitive(mesh, color).map(|primitive| {
            self.written.insert(mesh.id.as_str());
            self.scene.meshes.push(Mesh {
                name: mesh_name(mesh),
                primitives: vec![primitive],
            });
            self.scene.meshes.len() - 1
        });
        self.stored_meshes.insert(mesh.id.as_str(), index);
        index
    }

    /// The primitive of a stored tessellation: its own colour, its bound
    /// appearance's, or `color`.
    fn primitive(&mut self, mesh: &Tessellation, color: Option<Color>) -> Option<Primitive> {
        if mesh.colors().is_some()
            || !mesh.texture_coordinates().is_empty()
            || !mesh.channels().is_empty()
        {
            self.unwritten.channels.push(mesh.id.to_string());
        }
        let own = match &mesh.of {
            Meshed::Definition { color, .. } => *color,
            _ => None,
        };
        let color = own
            .or_else(|| self.colors.get(mesh.id.as_str()).copied())
            .or(color);
        let primitive = stored_primitive(mesh, color);
        if primitive.is_none() && mesh.triangle_count() > 0 {
            self.unwritten.past_range.push(mesh.id.to_string());
        }
        primitive
    }

    fn face_color(&self, face: &Face, body: &Body) -> Option<Color> {
        face.color
            .or_else(|| self.colors.get(face.id.as_str()).copied())
            .or_else(|| self.body_color(body))
    }

    fn body_color(&self, body: &Body) -> Option<Color> {
        body.color
            .or_else(|| self.colors.get(body.id.as_str()).copied())
    }

    fn finish(self, format: MeshFormat) -> (Scene, Vec<LossNote>) {
        let Self {
            ir,
            written,
            scene,
            unwritten,
            ..
        } = self;
        let mut losses = Vec::new();
        let name = format.name();
        if unwritten.tessellated > 0 {
            losses.push(MeshLossCode::BrepTessellated.note(
                format,
                format!(
                    "{} bodies were written as triangles; the {name} output holds no exact \
                     surface, curve, or topology",
                    unwritten.tessellated
                ),
            ));
        }
        let listed = [
            (
                MeshLossCode::FaceNotWritten,
                &unwritten.faces,
                "faces did not mesh and were not written",
            ),
            (
                MeshLossCode::HiddenNotWritten,
                &unwritten.hidden,
                "hidden or suppressed occurrences, bodies, and meshes were not written",
            ),
            (
                MeshLossCode::OverrideNotApplied,
                &unwritten.overrides,
                "occurrences and definitions state per-instance changes that were not applied",
            ),
            (
                MeshLossCode::PlacementCycle,
                &unwritten.cycles,
                "definitions place themselves and were not written inside themselves",
            ),
            (
                MeshLossCode::ExternalNotWritten,
                &unwritten.external,
                "definitions are stored in other documents and hold no geometry to write",
            ),
            (
                MeshLossCode::ChannelNotWritten,
                &unwritten.channels,
                "meshes hold per-element colours, texture coordinates, or channels that \
                 were not written",
            ),
            (
                MeshLossCode::MeshPastRange,
                &unwritten.past_range,
                "meshes pass the u32 index range and were not written",
            ),
        ];
        for (code, ids, what) in listed {
            if !ids.is_empty() {
                losses.push(code.note(format, format!("{} {what}: {}", ids.len(), ids.join("; "))));
            }
        }
        let hidden: BTreeSet<&str> = unwritten.hidden.iter().map(String::as_str).collect();
        for mesh in &ir.model.tessellations {
            let id = mesh.id.as_str();
            if written.contains(id) || hidden.contains(id) {
                continue;
            }
            match mesh.of {
                Meshed::Unresolved => {}
                Meshed::Body { .. } | Meshed::Display { .. } | Meshed::Pmi { .. } => losses.push(
                    MeshLossCode::DisplayMeshNotWritten
                        .note(format, format!("display mesh '{id}' was not written")),
                ),
                Meshed::Definition { .. } => losses.push(
                    MeshLossCode::DisplayMeshNotWritten
                        .note(format, format!("mesh body '{id}' was not written")),
                ),
            }
        }
        for id in &unwritten.unresolved {
            losses.push(MeshLossCode::MeshRoleUnresolved.note(
                format,
                format!(
                    "mesh '{id}' was written with an unresolved role, in the coordinates it states"
                ),
            ));
        }
        (scene, losses)
    }
}

/// The name of `definition`: its label, or its source name.
fn definition_name(definition: &ProductDefinition) -> Option<String> {
    definition
        .label
        .clone()
        .or_else(|| definition.source_name.clone())
}

/// The name of a stored mesh: its mesh-body name, or its id.
fn mesh_name(mesh: &Tessellation) -> String {
    match &mesh.of {
        Meshed::Definition {
            name: Some(name), ..
        } => name.as_str().to_owned(),
        _ => mesh.id.to_string(),
    }
}

/// Appends the triangles of `mesh` to the primitive of `color`. Returns
/// `false`, and appends nothing, where the primitive would pass the u32
/// index range.
fn append_face(primitives: &mut Vec<Primitive>, color: Option<Color>, mesh: &FaceMesh) -> bool {
    if mesh.triangles.is_empty() {
        return true;
    }
    let primitive = match primitives
        .iter()
        .position(|primitive| primitive.color == color)
    {
        Some(index) => &mut primitives[index],
        None => {
            primitives.push(Primitive {
                positions: Vec::new(),
                normals: Some(Vec::new()),
                triangles: Vec::new(),
                color,
            });
            let last = primitives.len() - 1;
            &mut primitives[last]
        }
    };
    let Some(end) = primitive.positions.len().checked_add(mesh.positions.len()) else {
        return false;
    };
    let Ok(first) = u32::try_from(primitive.positions.len()) else {
        return false;
    };
    if u32::try_from(end).is_err() {
        return false;
    }
    let mut triangles = Vec::with_capacity(mesh.triangles.len());
    for corners in &mesh.triangles {
        let mut triangle = [0_u32; 3];
        for (slot, corner) in triangle.iter_mut().zip(corners) {
            let Some(index) = u32::try_from(*corner)
                .ok()
                .and_then(|corner| first.checked_add(corner))
            else {
                return false;
            };
            *slot = index;
        }
        triangles.push(triangle);
    }
    primitive.positions.extend_from_slice(&mesh.positions);
    if let Some(normals) = primitive.normals.as_mut() {
        normals.extend_from_slice(&mesh.normals);
    }
    primitive.triangles.extend(triangles);
    true
}

/// The primitive of a stored tessellation in `color`. Corner normals split
/// each corner into a vertex of its own. `None` where the tessellation holds
/// no triangle or names a vertex it does not hold.
fn stored_primitive(mesh: &Tessellation, color: Option<Color>) -> Option<Primitive> {
    let positions: Vec<Point3> = mesh
        .vertices()
        .into_iter()
        .map(cadmpeg_ir::features::geometry::FinitePoint3::get)
        .collect();
    let triangles = mesh.triangles();
    if triangles.is_empty() {
        return None;
    }
    let vertex_normals = mesh.vertex_normals();
    let corner_normals = mesh.per_corner_normals();
    let corners = triangles.len().checked_mul(3)?;
    if !corner_normals.is_empty() && corner_normals.len() == corners {
        let mut split = Vec::with_capacity(corners);
        let mut normals = Vec::with_capacity(corners);
        let mut rows = Vec::with_capacity(triangles.len());
        for (triangle, corner) in triangles.iter().zip(corner_normals.chunks_exact(3)) {
            let mut row = [0_u32; 3];
            for ((slot, vertex), normal) in row.iter_mut().zip(triangle).zip(corner) {
                let position = positions.get(usize::try_from(*vertex).ok()?)?;
                *slot = u32::try_from(split.len()).ok()?;
                split.push(*position);
                normals.push(normal.get());
            }
            rows.push(row);
        }
        return Some(Primitive {
            positions: split,
            normals: Some(normals),
            triangles: rows,
            color,
        });
    }
    let count = positions.len();
    let indexed = triangles
        .iter()
        .flatten()
        .all(|vertex| usize::try_from(*vertex).is_ok_and(|vertex| vertex < count));
    if !indexed {
        return None;
    }
    let normals = (vertex_normals.len() == count).then(|| {
        vertex_normals
            .into_iter()
            .map(cadmpeg_ir::features::geometry::FiniteVector3::get)
            .collect()
    });
    Some(Primitive {
        positions,
        normals,
        triangles,
        color,
    })
}
