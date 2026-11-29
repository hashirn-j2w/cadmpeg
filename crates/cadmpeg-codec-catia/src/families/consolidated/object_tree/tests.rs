// SPDX-License-Identifier: Apache-2.0

use super::{loop_edge_reversal, push_ref};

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
    assert_eq!(senses, Some(vec![true, true, true]));
}

#[test]
fn a_two_edge_loop_takes_the_stored_sense_bits() {
    // Both edges run a -> b; either reversal closes the cycle.
    let vertices = [[1, 2], [1, 2]];
    // Bit 2 set (edge 0 forward), bit 5 clear (edge 1 reversed).
    assert_eq!(
        loop_edge_reversal(&vertices, &[0b0000_0100], 0x41),
        Some(vec![false, true])
    );
    // Sense bit 80 reverses the loop.
    assert_eq!(
        loop_edge_reversal(&vertices, &[0b0010_0000], 0xc1),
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
