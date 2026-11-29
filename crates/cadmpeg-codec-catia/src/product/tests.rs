// SPDX-License-Identifier: Apache-2.0
use super::{
    product_container_id, read, transfer, ContainerId, DocumentLink, Placement, Prototype,
};
use crate::loss::CatiaLossCode;
use crate::native::CatiaNative;
use crate::test_support::test_product::{
    document, document_after, document_of, position_packet, stream, stream_linking, BOLT_DOCUMENT, BOLT_INSTANCE, FRAME_INSTANCE,
    OWN_DOCUMENT, ROOT, WHEEL_DOCUMENT, WHEEL_INSTANCE, WHEEL_SLOTS,
};
use crate::test_support::with_service_context;
use cadmpeg_core::text::NonBlankString;
use cadmpeg_ir::document::CadIr;
use cadmpeg_ir::products::{ProductDefinitionKind, Storage};

fn state(
    file: &[u8],
    native: &CatiaNative,
    ir: &mut CadIr,
    losses: &mut Vec<cadmpeg_ir::report::loss::LossNote>,
) -> Option<super::ComponentDigests> {
    let mut refusal = crate::nurbs::LaneRefusals::new();
    with_service_context(|ctx| transfer(ctx, ir, file, native, &mut refusal, losses))
        .expect("transfer the product structure")
        .map(|product| product.component_files)
}

const IDENTITY_SLOTS: [f64; 12] = [1.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0];

#[test]
fn root_product_lists_linked_and_stored_instances() {
    let file = stream(&position_packet(&WHEEL_SLOTS));
    let (structures, unresolved) = read(&file, &CatiaNative::decode(&file));
    assert_eq!(unresolved, 0);
    let [structure] = structures.as_slice() else {
        panic!("one product structure");
    };
    assert_eq!(structure.root_entity, ROOT);
    assert_eq!(structure.part_number.as_deref(), Some("PN-ROOT"));
    assert_eq!(structure.unread_components, 0);
    let [wheel, frame] = structure.instances.as_slice() else {
        panic!("two root instances");
    };
    assert_eq!(wheel.entity_id, WHEEL_INSTANCE);
    assert_eq!(wheel.name.as_deref(), Some("Wheel.1"));
    assert_eq!(wheel.placement, Placement::Slots(WHEEL_SLOTS));
    assert_eq!(
        wheel.prototype,
        Prototype::Document(DocumentLink {
            container: ContainerId(WHEEL_DOCUMENT),
            entity: 2,
        })
    );
    assert_eq!(frame.entity_id, FRAME_INSTANCE);
    assert_eq!(frame.name.as_deref(), Some("Frame.1"));
    assert_eq!(frame.placement, Placement::Unstated);
    let Prototype::Component(nested) = &frame.prototype else {
        panic!("a component stored in the document");
    };
    let [bolt] = nested.as_slice() else {
        panic!("one nested instance");
    };
    assert_eq!(bolt.entity_id, BOLT_INSTANCE);
    assert_eq!(bolt.name.as_deref(), Some("Bolt.1"));
    assert_eq!(bolt.placement, Placement::Slots(IDENTITY_SLOTS));
    assert_eq!(
        bolt.prototype,
        Prototype::Document(DocumentLink {
            container: ContainerId(BOLT_DOCUMENT),
            entity: 2,
        })
    );
}

#[test]
fn placement_with_a_missing_slot_is_unread() {
    let file = stream(&position_packet(&WHEEL_SLOTS[..11]));
    let (structures, _) = read(&file, &CatiaNative::decode(&file));
    assert_eq!(structures[0].instances[0].placement, Placement::Unread);
}

#[test]
fn placement_with_a_non_finite_slot_is_unread() {
    let mut slots = WHEEL_SLOTS;
    slots[10] = f64::NAN;
    let file = stream(&position_packet(&slots));
    let (structures, _) = read(&file, &CatiaNative::decode(&file));
    assert_eq!(structures[0].instances[0].placement, Placement::Unread);
}

#[test]
fn product_container_identifier_follows_the_declaration_marker() {
    let file = document(&stream(&position_packet(&WHEEL_SLOTS)));
    assert_eq!(product_container_id(&file), Some(ContainerId(OWN_DOCUMENT)));
    assert_eq!(
        ContainerId(OWN_DOCUMENT).to_string(),
        "726f6f742d636f6e7461696e65722121"
    );
}

#[test]
fn transfer_states_an_assembly_with_placed_occurrences() {
    let file = document(&stream(&position_packet(&WHEEL_SLOTS)));
    let native = CatiaNative::decode(&file);
    let mut ir = CadIr::empty();
    let mut losses = Vec::new();
    let component_files = state(&file, &native, &mut ir, &mut losses);
    assert_eq!(component_files, Some(Vec::new()));

    let definitions = &ir.model.product_definitions;
    let root = definitions
        .iter()
        .find(|definition| definition.is_root())
        .expect("root definition");
    assert_eq!(root.kind, Some(ProductDefinitionKind::Assembly));
    assert_eq!(root.part_number.as_deref(), Some("PN-ROOT"));
    assert_eq!(root.occurrences.len(), 2);
    let Storage::File { document, .. } = &root.storage else {
        panic!("root is stored in the root file");
    };
    assert_eq!(
        document.document_id.as_ref().map(NonBlankString::as_str),
        Some("726f6f742d636f6e7461696e65722121")
    );

    let occurrence = |name: &str| {
        ir.model
            .occurrences
            .iter()
            .find(|occurrence| occurrence.name.as_deref() == Some(name))
            .expect("named occurrence")
    };
    let definition = |id: &cadmpeg_ir::ids::ProductDefinitionId| {
        definitions
            .iter()
            .find(|definition| definition.id == *id)
            .expect("placed definition")
    };
    let wheel = occurrence("Wheel.1");
    assert_eq!(
        wheel.transform.expect("stored placement").affine_rows(),
        [
            [0.0, -1.0, 0.0, 10.0],
            [1.0, 0.0, 0.0, 20.0],
            [0.0, 0.0, 1.0, 30.0],
        ]
    );
    let Storage::External(wheel_document) = &definition(&wheel.prototype).storage else {
        panic!("the wheel document is not opened");
    };
    assert_eq!(
        wheel_document.document_id.as_ref().map(NonBlankString::as_str),
        Some("776865656c2d636f6e7461696e657221")
    );
    assert_eq!(
        wheel_document.object.as_ref().map(NonBlankString::as_str),
        Some("2")
    );

    let frame = occurrence("Frame.1");
    assert_eq!(frame.transform, None);
    let frame_definition = definition(&frame.prototype);
    assert_eq!(frame_definition.storage, Storage::Embedded);
    let [bolt] = frame_definition.occurrences.as_slice() else {
        panic!("the component owns one occurrence");
    };
    assert_eq!(occurrence("Bolt.1").id, *bolt);
    assert!(root.occurrences.contains(&wheel.id) && root.occurrences.contains(&frame.id));

    let codes = losses.iter().map(|loss| loss.code.clone()).collect::<Vec<_>>();
    assert_eq!(
        codes,
        [
            CatiaLossCode::AssemblyComponentsExternal.kind(),
            CatiaLossCode::AssemblyPlacementAxisOrderAssumed.kind(),
        ]
    );
}

#[test]
fn transfer_charges_an_unread_placement_and_keeps_the_occurrence() {
    let file = document(&stream(&position_packet(&WHEEL_SLOTS[..11])));
    let native = CatiaNative::decode(&file);
    let mut ir = CadIr::empty();
    let mut losses = Vec::new();
    state(&file, &native, &mut ir, &mut losses);
    let wheel = ir
        .model
        .occurrences
        .iter()
        .find(|occurrence| occurrence.name.as_deref() == Some("Wheel.1"))
        .expect("the instance keeps its occurrence");
    assert_eq!(wheel.transform, None);
    assert!(losses
        .iter()
        .any(|loss| loss.code == CatiaLossCode::AssemblyPlacementUnread.kind()));
}

#[test]
fn part_records_state_no_product_structure() {
    let file = crate::test_support::test_feature_tree::stream(
        &crate::test_support::test_feature_tree::part(),
    );
    let native = CatiaNative::decode(&file);
    let mut ir = CadIr::empty();
    let mut losses = Vec::new();
    assert_eq!(state(&file, &native, &mut ir, &mut losses), None);
    assert!(ir.model.occurrences.is_empty() && losses.is_empty());
}

/// Sibling files held in memory, by name.
#[derive(Debug)]
struct Folder(Vec<(&'static str, Vec<u8>)>);

impl Folder {
    fn file(&self, name: &str) -> Result<&[u8], String> {
        self.0
            .iter()
            .find(|(sibling, _)| *sibling == name)
            .map(|(_, bytes)| bytes.as_slice())
            .ok_or_else(|| format!("{name}: no such file"))
    }
}

impl cadmpeg_core::decode::Companions for Folder {
    fn open(
        &self,
        _anchor: Option<&str>,
        path: &str,
        _max_bytes: u64,
    ) -> Result<cadmpeg_core::decode::Companion, String> {
        Ok(cadmpeg_core::decode::Companion {
            id: path.to_owned(),
            bytes: self.file(path)?.to_vec(),
        })
    }

    fn siblings(&self, _anchor: Option<&str>) -> Result<Vec<String>, String> {
        Ok(self.0.iter().map(|(name, _)| (*name).to_owned()).collect())
    }

    fn read_at(
        &self,
        _anchor: Option<&str>,
        path: &str,
        offset: u64,
        len: u64,
    ) -> Result<Vec<u8>, String> {
        let bytes = self.file(path)?;
        let start = usize::try_from(offset).unwrap().min(bytes.len());
        let end = start
            .saturating_add(usize::try_from(len).unwrap())
            .min(bytes.len());
        Ok(bytes[start..end].to_vec())
    }
}

#[test]
fn sibling_documents_resolve_by_product_container_identifier() {
    const AXLE_DOCUMENT: [u8; 16] = *b"axle-container!!";
    const HUB_DOCUMENT: [u8; 16] = *b"hub-container!!!";
    let identity = position_packet(&IDENTITY_SLOTS);
    let wheel = document_of(
        &WHEEL_DOCUMENT,
        &stream_linking(&identity, &AXLE_DOCUMENT, &HUB_DOCUMENT),
    );
    let cylinder = crate::test_support::test_container::zero_entity_cylinder_catpart();
    let bolt_part = document_after(256, &BOLT_DOCUMENT, &cylinder[16..]);
    let folder = Folder(vec![
        ("axle.CATPart", document_after(1024, &AXLE_DOCUMENT, &[])),
        ("bolt-a.CATPart", bolt_part.clone()),
        ("bolt-b.CATPart", document_of(&BOLT_DOCUMENT, &[])),
        ("notes.txt", b"not a document".to_vec()),
        ("wheel.CATProduct", wheel.clone()),
    ]);
    let file = document(&stream(&position_packet(&WHEEL_SLOTS)));
    let native = CatiaNative::decode(&file);
    let mut ir = CadIr::empty();
    let mut losses = Vec::new();
    let mut refusal = crate::nurbs::LaneRefusals::new();
    let arena = cadmpeg_core::decode::DecodeArena::new();
    let (ctx, _) = cadmpeg_core::decode::DecodeContext::from_root_bytes(
        &[],
        &arena,
        &cadmpeg_core::decode::DecodePolicy::service(),
    )
    .expect("build the decode context");
    let ctx = ctx.with_companions(&folder);
    let digests = transfer(&ctx, &mut ir, &file, &native, &mut refusal, &mut losses)
        .expect("transfer the product structure")
        .expect("the document states instances")
        .component_files;

    let definition = |id: &str| {
        ir.model
            .product_definitions
            .iter()
            .find(|definition| definition.id.as_str() == id)
            .unwrap_or_else(|| panic!("definition {id}"))
    };
    let occurrence = |id: &str| {
        ir.model
            .occurrences
            .iter()
            .find(|occurrence| occurrence.id.as_str() == id)
            .unwrap_or_else(|| panic!("occurrence {id}"))
    };

    let wheel_file = definition("catia:model:product-definition#file-1");
    let Storage::File {
        document: wheel_document,
        source: Some(_),
    } = &wheel_file.storage
    else {
        panic!("the wheel product is a component file");
    };
    assert_eq!(
        wheel_document.path.as_ref().map(NonBlankString::as_str),
        Some("wheel.CATProduct")
    );
    assert_eq!(wheel_file.kind, Some(ProductDefinitionKind::Assembly));
    assert!(digests.contains(&(
        wheel_file.id.clone(),
        cadmpeg_ir::hash::digest::Sha256Digest::digest(&wheel)
    )));
    assert_eq!(
        wheel_file
            .occurrences
            .iter()
            .map(cadmpeg_ir::ids::OccurrenceId::as_str)
            .collect::<Vec<_>>(),
        [
            format!("catia:file-1@model:occurrence#instance-{}-5", graph_offset(&wheel)),
            format!("catia:file-1@model:occurrence#instance-{}-8", graph_offset(&wheel)),
        ]
    );
    let nested_wheel = occurrence(wheel_file.occurrences[0].as_str());
    let axle_file = definition(nested_wheel.prototype.as_str());
    let Storage::File {
        document: axle,
        source: Some(_),
    } = &axle_file.storage
    else {
        panic!("a located part document is a component file");
    };
    assert!(axle_file.id.as_str().starts_with("catia:file-1@model:"));
    assert_eq!(axle_file.kind, Some(ProductDefinitionKind::Part));
    assert_eq!(
        axle.path.as_ref().map(NonBlankString::as_str),
        Some("axle.CATPart")
    );

    let bolt = ir
        .model
        .occurrences
        .iter()
        .find(|occurrence| {
            occurrence.name.as_deref() == Some("Bolt.1")
                && occurrence.id.as_str().starts_with("catia:model:")
        })
        .expect("the root file's bolt instance");
    let bolt_file = definition(bolt.prototype.as_str());
    let Storage::File {
        document: bolt_document,
        ..
    } = &bolt_file.storage
    else {
        panic!("a located part document is a component file");
    };
    assert_eq!(
        bolt_document.path.as_ref().map(NonBlankString::as_str),
        Some("bolt-a.CATPart")
    );
    let key = bolt_file.id.as_str().rsplit_once('#').expect("definition key").1;
    let scope = format!("catia:{key}@");
    assert!(!ir.geometry.surfaces.is_empty());
    assert!(ir
        .geometry
        .surfaces
        .iter()
        .all(|surface| surface.id.as_str().starts_with(&scope)));
    assert!(digests.iter().any(|(id, digest)| *id == bolt_file.id
        && *digest == cadmpeg_ir::hash::digest::Sha256Digest::digest(&bolt_part)));
    assert!(losses
        .iter()
        .any(|loss| loss.code == CatiaLossCode::AssemblyDocumentPathAssumed.kind()));
    assert!(losses
        .iter()
        .any(|loss| loss.code == CatiaLossCode::AssemblyComponentRecordsOmitted.kind()));
    let hub = definition(&format!(
        "catia:file-1@model:product-definition#document-{}-2",
        ContainerId(HUB_DOCUMENT)
    ));
    let Storage::External(hub_document) = &hub.storage else {
        panic!("an absent document is not opened");
    };
    assert_eq!(hub_document.path, None);
}

/// Byte offset of the object graph root in `file`.
fn graph_offset(file: &[u8]) -> u64 {
    CatiaNative::decode(file).object_graphs[0].byte_offset
}
