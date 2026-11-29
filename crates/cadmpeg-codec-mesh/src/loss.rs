// SPDX-License-Identifier: Apache-2.0
//! Stable loss vocabulary of the mesh writers.
//!
//! [`MeshLossCode::note`] is the single construction path for a [`LossNote`]
//! in this crate. The code fixes the severity and the taxonomy. The output
//! format selects the namespace, so a glTF write charges `gltf/<code>`.

use cadmpeg_ir::report::loss::{LossNote, NamespacedLossKind};

use crate::scene::MeshFormat;

cadmpeg_ir::loss_codes! {
/// A stable, machine-readable identifier for one mesh-write loss.
#[derive(Debug, Clone, Copy, PartialEq, Eq, PartialOrd, Ord, Hash)]
pub(crate) enum MeshLossCode {
    /// Bodies were written as triangles: their exact surfaces, curves, and
    /// topology were not written.
    BrepTessellated => ("export.brep-tessellated", Info, TopologyNotTransferred),
    /// A face that the tessellator refuses was not written.
    FaceNotWritten => ("export.face-not-written", Warning, GeometryNotTransferred),
    /// A display mesh was not written: its body or definition was written
    /// from other geometry, or it draws an annotation.
    DisplayMeshNotWritten => ("export.display-mesh-not-written", Warning, TessellationOmitted),
    /// A mesh of unresolved role was written in the coordinates it states.
    MeshRoleUnresolved => ("export.mesh-role-unresolved", Warning, ReferenceGraphNotClosed),
    /// A hidden or suppressed occurrence, body, or mesh was not written.
    HiddenNotWritten => ("export.hidden-not-written", Info, AttributesNotTransferred),
    /// A per-instance override or substitute body was not applied.
    OverrideNotApplied => ("export.override-not-applied", Warning, AssemblyPlacementsNotTransferred),
    /// An occurrence that places a definition inside itself was not written.
    PlacementCycle => ("export.placement-cycle", Warning, AssemblyPlacementsNotTransferred),
    /// A definition stored in another document holds no geometry to write.
    ExternalNotWritten => ("export.external-not-written", Info, AssemblyComponentsExternal),
    /// Colours were not written: the format holds none.
    ColorNotWritten => ("export.color-not-written", Info, AttributesNotTransferred),
    /// Appearances were written as their base colour only.
    AppearanceReduced => ("export.appearance-reduced", Info, MaterialNotTransferred),
    /// Per-element colours, texture coordinates, and channels of a mesh were
    /// not written.
    ChannelNotWritten => ("export.channel-not-written", Info, AttributesNotTransferred),
    /// Coordinates were written as binary32 values.
    VertexPrecision => ("export.vertex-precision", Info, MeshVertexPrecision),
    /// A mesh past the format's index or coordinate range was not written.
    MeshPastRange => ("export.mesh-past-range", Warning, GeometryNotTransferred),
}
}

impl MeshLossCode {
    /// The loss of this code in the namespace of `format`.
    pub(crate) fn note(self, format: MeshFormat, message: impl Into<String>) -> LossNote {
        let kind = NamespacedLossKind::new(format.namespace(), self.code(), self.shared_taxonomy());
        LossNote::new(kind, message).with_severity(self.severity())
    }
}

#[cfg(test)]
mod tests;
