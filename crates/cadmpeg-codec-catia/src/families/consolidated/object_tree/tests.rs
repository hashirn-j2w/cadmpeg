// SPDX-License-Identifier: Apache-2.0

use super::{bounded_plane, loop_edge_reversal, push_ref};

#[test]
fn restated_references_use_the_shortest_positional_token() {
    for (id, expected) in [
        (0x05, vec![0x85]),
        (0x80, vec![0x08, 0x80]),
        (0x1234, vec![0x18, 0x34, 0x12]),
        (0x12_3456, vec![0x38, 0x56, 0x34, 0x12]),
    ] {
        let mut out = Vec::new();
        push_ref(&mut out, id).expect("an id below 2^24");
        assert_eq!(out, expected);
        let mut position = 0;
        assert_eq!(
            crate::wire::tokens::object_ref(&out, &mut position, true),
            Some(id)
        );
        assert_eq!(position, out.len());
    }
}

#[test]
fn a_triangle_loop_has_one_closed_sense_assignment() {
    // Edges (a,b), (c,a), (b,c) close only when every edge is reversed.
    let senses = loop_edge_reversal(&[[1, 2], [3, 1], [2, 3]], &[0x00, 0x00], 0x41);
    assert_eq!(
        senses.map(|senses| senses.reversed),
        Some(vec![true, true, true])
    );
}

#[test]
fn a_two_edge_loop_takes_the_stored_sense_bits() {
    // Both edges run a -> b; either reversal closes the cycle.
    let vertices = [[1, 2], [1, 2]];
    // Bit 2 set (edge 0 forward), bit 5 clear (edge 1 reversed).
    assert_eq!(
        loop_edge_reversal(&vertices, &[0b0000_0100], 0x41).map(|senses| senses.reversed),
        Some(vec![false, true])
    );
    // Sense bit 80 reverses the loop.
    assert_eq!(
        loop_edge_reversal(&vertices, &[0b0010_0000], 0xc1).map(|senses| senses.reversed),
        Some(vec![false, true])
    );
}

#[test]
fn restated_analytic_faces_transfer_as_one_complete_graph() {
    let path = std::path::Path::new(env!("CARGO_MANIFEST_DIR"))
        .join("../../corpus/nist-pmi/catia/nist_ftc_07_asme1_rd_ct5290_ra.CATPart");
    let bytes = std::fs::read(path).expect("read FTC-07");
    let ctx = cadmpeg_core::decode::test_support::service_decode_context();
    let scan = crate::container::scan_bytes(&ctx, bytes.as_slice()).expect("scan");
    let sources = crate::container::consolidated_record_sources(&scan);
    let records = crate::wire::records::consolidated_records_in_sources(&scan.data, &sources)
        .expect("records");
    let mut refusal = crate::nurbs::LaneRefusals::new();
    let tree = super::object_tree(&scan.data, &records, &mut refusal).expect("tree");
    let faces = tree.records.iter().filter(|r| r.class == 0x5f).count();
    assert!(faces > 0);
    assert!(faces <= tree.source_faces);
    let restated = crate::families::b5::graph::parse_from_restated_records(
        &ctx,
        &tree.records,
        &tree.nurbs_surfaces,
        &tree.jet_pcurves,
        None,
        &mut refusal,
    )
    .expect("graph")
    .expect("a restated graph");
    assert!(restated.graph.complete);
    assert_eq!(restated.graph.faces.len() + restated.withheld.len(), faces);
}

#[test]
fn restated_loops_traverse_each_shared_edge_in_opposite_senses() {
    let path = std::path::Path::new(env!("CARGO_MANIFEST_DIR"))
        .join("../../corpus/nist-pmi/catia/nist_ftc_07_asme1_rd_ct5290_ra.CATPart");
    let bytes = std::fs::read(path).expect("read FTC-07");
    let ctx = cadmpeg_core::decode::test_support::service_decode_context();
    let scan = crate::container::scan_bytes(&ctx, bytes.as_slice()).expect("scan");
    let sources = crate::container::consolidated_record_sources(&scan);
    let records = crate::wire::records::consolidated_records_in_sources(&scan.data, &sources)
        .expect("records");
    let mut refusal = crate::nurbs::LaneRefusals::new();
    let tree = super::object_tree(&scan.data, &records, &mut refusal).expect("tree");
    // `<80+n> (pcurve edge){m} surface <80+m> <3 framing bytes> (<i16le>{3}){m}`.
    let mut uses = std::collections::HashMap::<u32, Vec<bool>>::new();
    for record in tree.records.iter().filter(|record| record.class == 0x62) {
        let payload = &record.payload;
        let mut at = 1;
        let references = (0..payload[0] - 0x80)
            .map(|_| crate::wire::tokens::object_ref(payload, &mut at, true).expect("reference"))
            .collect::<Vec<_>>();
        let members = usize::from(payload[at] - 0x80);
        at += 4;
        for (member, edge) in references.chunks_exact(2).map(|pair| pair[1]).enumerate() {
            let control = &payload[at + 6 * member..at + 6 * member + 2];
            uses.entry(edge)
                .or_default()
                .push(i16::from_le_bytes([control[0], control[1]]) < 0);
        }
        assert_eq!(references.len(), 2 * members + 1);
    }
    let shared = uses.values().filter(|senses| senses.len() == 2).count();
    assert!(shared > 0);
    for (edge, senses) in &uses {
        if let [first, second] = senses[..] {
            assert_ne!(first, second, "edge {edge} runs one way in both loops");
        }
    }
}

#[test]
fn a_bounded_plane_keeps_its_limits_and_restores_the_omitted_y_components() {
    let (cos, sin) = (0.6_f64, 0.8_f64);
    let fields = [1.0, 2.0, 3.0, cos, -sin, -sin, -cos, -4.0, 5.0, -2.0, 3.0];
    let mut payload = vec![0xa4, 0x20];
    for field in fields {
        payload.extend_from_slice(&field.to_le_bytes());
    }
    let restated = bounded_plane(&payload).expect("an orthonormal bounded plane");
    let values = restated[1..]
        .chunks_exact(8)
        .map(|bytes| f64::from_le_bytes(bytes.try_into().expect("eight bytes")))
        .collect::<Vec<_>>();
    assert_eq!(restated[0], 0x80);
    assert_eq!(
        values,
        [1.0, 2.0, 3.0, cos, 0.0, -sin, -sin, 0.0, -cos, 1.0, 1.0, -4.0, 5.0, -2.0, 3.0]
    );

    let mut skewed = payload.clone();
    skewed[2 + 8 * 5..2 + 8 * 6].copy_from_slice(&sin.to_le_bytes());
    assert!(bounded_plane(&skewed).is_none());
}
