// SPDX-License-Identifier: Apache-2.0
//! Synthetic product documents: a root product, instances with placements,
//! document links, and a component stored in the document.

use crate::container::{DIR_MAGIC, OUTER_MAGIC};
use crate::test_support::test_bytes::be32;
use crate::test_support::test_object_graph::{
    catalog_stream, entity_table_record_with_definition_and_value, object_graph_from_records,
    object_graph_record,
};

/// Zero-based catalog ordinals, so each tag is `ordinal + 0x34`.
const CATALOG: [&str; 17] = [
    "CATCatalogManager",
    "catalogManager",
    "catalogLinks",
    "",
    "ASMPRODUCT",
    "ASMProduct",
    "_Component",
    "_BagRepsList",
    "_PartNumber",
    "PN-ROOT",
    "_InstanceName",
    "Wheel.1",
    "PRDBAGREP",
    "3DIC",
    "_Position",
    "Frame.1",
    "Bolt.1",
];
const PRODUCT: u8 = 0x38;
const COMPONENT: u8 = 0x3a;
const BAGS: u8 = 0x3b;
const PART_NUMBER: u8 = 0x3c;
const ROOT_NUMBER: u8 = 0x3d;
const INSTANCE_NAME: u8 = 0x3e;
const WHEEL: u8 = 0x3f;
const BAG: u8 = 0x40;
const POSITION: u8 = 0x42;
const FRAME: u8 = 0x43;
const BOLT: u8 = 0x44;

pub(crate) const ROOT: u32 = 2;
pub(crate) const WHEEL_INSTANCE: u32 = 5;
pub(crate) const FRAME_INSTANCE: u32 = 8;
pub(crate) const BOLT_INSTANCE: u32 = 9;
pub(crate) const WHEEL_DOCUMENT: [u8; 16] = *b"wheel-container!";
pub(crate) const BOLT_DOCUMENT: [u8; 16] = *b"bolt-container!!";
pub(crate) const OWN_DOCUMENT: [u8; 16] = *b"root-container!!";

/// A quarter turn about Z and the origin `(10, 20, 30)`: the X axis image
/// `(0, 1, 0)`, the Y axis image `(-1, 0, 0)`, the Z axis image `(0, 0, 1)`.
pub(crate) const WHEEL_SLOTS: [f64; 12] = [
    0.0, 1.0, 0.0, -1.0, 0.0, 0.0, 0.0, 0.0, 1.0, 10.0, 20.0, 30.0,
];

/// Entity identity, definition prefix, value payload, object head, and
/// object payload of one paired record.
type Record = (u32, Vec<u8>, Vec<u8>, Vec<u8>, Vec<u8>);

fn product_prefix(flags: u8) -> Vec<u8> {
    vec![0x00, flags, PRODUCT, PRODUCT + 1]
}

fn string_packet(field: u8, kind: u8, value: u8) -> Vec<u8> {
    vec![field, 0x82, 0xe8, kind, 0x12, 0x37, value, 0xfe, 0xfe]
}

/// A placement packet whose slots store one as `E7`, zero as `E8`, and any
/// other value as `E6 <f64le>`.
pub(crate) fn position_packet(slots: &[f64]) -> Vec<u8> {
    let mut bytes = vec![POSITION, 0xd3, 0xb6, 0xe8, 0xf4, 0x07, 0x37, 0x8d, 0x81];
    for slot in slots {
        if slot.to_bits() == 1.0_f64.to_bits() {
            bytes.push(0xe7);
        } else if slot.to_bits() == 0.0_f64.to_bits() {
            bytes.push(0xe8);
        } else {
            bytes.push(0xe6);
            bytes.extend_from_slice(&slot.to_le_bytes());
        }
    }
    bytes.extend_from_slice(&[0xfe, 0xfe]);
    bytes
}

fn linked_head(container: &[u8; 16], entity: u32) -> Vec<u8> {
    let mut head = vec![0x14, 0x00, 0xe5, 29, 0, 0, 0, 0x11, 0x03];
    head.extend_from_slice(container);
    head.extend_from_slice(&[0x07, 0x00, 0x00, 0x00, 0x05, 0x00, 0x09]);
    head.extend_from_slice(&entity.to_le_bytes());
    head.extend_from_slice(&[0x86, 0x83]);
    head
}

fn list(field: u8, entities: &[u8]) -> Vec<u8> {
    let mut bytes = vec![field, 0x81 + u8::try_from(entities.len()).unwrap(), 0x81];
    for entity in entities {
        bytes.extend_from_slice(&[0x81 + entity, 0x81]);
    }
    bytes
}

fn terminated(mut payload: Vec<u8>) -> Vec<u8> {
    payload.push(0xfe);
    payload
}

/// The record stream of a product whose root lists `Wheel.1`, placed by
/// `wheel_position` and linked to [`WHEEL_DOCUMENT`], and the component
/// `Frame.1`, stored in the document, which lists `Bolt.1`, placed at the
/// identity and linked to [`BOLT_DOCUMENT`].
pub(crate) fn stream(wheel_position: &[u8]) -> Vec<u8> {
    stream_linking(wheel_position, &WHEEL_DOCUMENT, &BOLT_DOCUMENT)
}

/// [`stream`] whose two links name the containers `wheel` and `bolt`.
pub(crate) fn stream_linking(wheel_position: &[u8], wheel: &[u8; 16], bolt: &[u8; 16]) -> Vec<u8> {
    let local_head = [0x14, 0x01, 0x83, 0x83];
    let identity = [1.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0];
    let records: [Record; 6] = [
        (
            ROOT,
            product_prefix(0x04),
            string_packet(PART_NUMBER, 0xc1, ROOT_NUMBER),
            vec![0x04, 0x01, 0x82],
            terminated(list(COMPONENT, &[5, 8])),
        ),
        (
            WHEEL_INSTANCE,
            product_prefix(0x0d),
            string_packet(INSTANCE_NAME, 0xc0, WHEEL),
            linked_head(wheel, 2),
            terminated(list(BAGS, &[6])),
        ),
        (
            6,
            vec![0x00, 0x01, BAG, BAG + 1],
            wheel_position.to_vec(),
            local_head.to_vec(),
            vec![0xfe],
        ),
        (
            FRAME_INSTANCE,
            product_prefix(0x0d),
            string_packet(INSTANCE_NAME, 0xc0, FRAME),
            local_head.to_vec(),
            terminated(list(COMPONENT, &[9])),
        ),
        (
            BOLT_INSTANCE,
            product_prefix(0x0d),
            string_packet(INSTANCE_NAME, 0xc0, BOLT),
            linked_head(bolt, 2),
            terminated(list(BAGS, &[10])),
        ),
        (
            10,
            vec![0x00, 0x01, BAG, BAG + 1],
            position_packet(&identity),
            local_head.to_vec(),
            vec![0xfe],
        ),
    ];
    let mut bytes = Vec::new();
    for (entity, prefix, value, _, _) in &records {
        bytes.extend(entity_table_record_with_definition_and_value(
            *entity, prefix, value,
        ));
    }
    bytes.push(0xde);
    let objects = records
        .iter()
        .map(|(_, _, _, head, payload)| object_graph_record(head, payload))
        .collect::<Vec<_>>();
    bytes.extend(object_graph_from_records(&objects));
    bytes.extend(catalog_stream(&CATALOG));
    bytes
}

/// A product document whose outer `Data` stream declares the product
/// container [`OWN_DOCUMENT`] and then holds `records`.
pub(crate) fn document(records: &[u8]) -> Vec<u8> {
    document_of(&OWN_DOCUMENT, records)
}

/// [`document`] whose product container has the identifier `container`.
pub(crate) fn document_of(container: &[u8; 16], records: &[u8]) -> Vec<u8> {
    document_after(0, container, records)
}

/// [`document_of`] whose `Data` stream holds `leading` bytes of other
/// declarations before the product container declaration.
pub(crate) fn document_after(leading: usize, container: &[u8; 16], records: &[u8]) -> Vec<u8> {
    let mut data = vec![0; leading + 40];
    let data_start = leading;
    let declaration = &mut data[data_start..];
    declaration[8..12].copy_from_slice(b"\x01\x00\x05\x00");
    declaration[12..16].copy_from_slice(&1u32.to_le_bytes());
    declaration[16..24].copy_from_slice(b"\x01\x00\x6c\x00\x02\x00\x00\x00");
    declaration[32..36].copy_from_slice(b"\x02\x00\x81\x20");
    data.extend_from_slice(b"\x04\x00\x00\x00CATProdCont\0CATFeatCont\0");
    data.extend_from_slice(b"\x03\x00\xf7\x00\x03\x00\x00\x00");
    data.extend_from_slice(container);
    data.extend_from_slice(records);

    let offset = 16u32;
    let length = u32::try_from(data.len()).unwrap();
    let mut dir = DIR_MAGIC.to_vec();
    let name = "Data";
    dir.extend_from_slice(&u16::try_from(name.len() * 2 + 2).unwrap().to_le_bytes());
    for unit in name.encode_utf16() {
        dir.extend_from_slice(&unit.to_le_bytes());
    }
    dir.extend_from_slice(&[0, 0, 0]);
    let mut frame = vec![0u8; 0x54];
    frame[0x0c..0x10].copy_from_slice(&be32(length));
    frame[0x50..0x54].copy_from_slice(&be32(1));
    for word in [offset, length, length, 0, 0] {
        frame.extend_from_slice(&be32(word));
    }
    dir.extend(frame);
    dir.extend_from_slice(b"CB__END");

    let mut file = OUTER_MAGIC.to_vec();
    file.extend_from_slice(&be32(offset + length));
    file.extend_from_slice(&be32(u32::try_from(dir.len()).unwrap()));
    file.extend(data);
    file.extend(dir);
    file
}
