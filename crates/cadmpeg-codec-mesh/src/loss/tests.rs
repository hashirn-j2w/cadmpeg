// SPDX-License-Identifier: Apache-2.0
use std::collections::BTreeSet;

use super::MeshLossCode;
use crate::scene::MeshFormat;

#[test]
fn codes_are_unique_export_codes() {
    let codes: BTreeSet<&str> = MeshLossCode::ALL.iter().map(|code| code.code()).collect();
    assert_eq!(codes.len(), MeshLossCode::ALL.len());
    assert!(codes.iter().all(|code| code.starts_with("export.")));
}

#[test]
fn note_takes_the_namespace_of_the_format() {
    for (format, namespace) in [
        (MeshFormat::Gltf, "gltf"),
        (MeshFormat::Obj, "obj"),
        (MeshFormat::Stl, "stl"),
    ] {
        let note = MeshLossCode::FaceNotWritten.note(format, "x");
        assert_eq!(
            note.code.to_string(),
            format!("{namespace}/export.face-not-written")
        );
    }
}
