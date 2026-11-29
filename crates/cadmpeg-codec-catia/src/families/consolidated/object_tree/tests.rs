// SPDX-License-Identifier: Apache-2.0

use super::{
    bounded_plane, class_21_spline, loop_edge_reversal, masked_plane, push_ref,
    referenced_line_chart, wrapper_payload, UNBOUNDED_LIMIT,
};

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

fn f64s(values: &[f64]) -> Vec<u8> {
    values
        .iter()
        .flat_map(|value| value.to_le_bytes())
        .collect()
}

/// `05 01 <degree> <knot_count> 04 <knots> <multiplicity lane> <poles> <suffix>`
/// with a zero-based occurrence of length `span`.
fn class_21_payload(degree: u8, knots: &[f64], lane: &[u8], poles: usize, span: f64) -> Vec<u8> {
    let count = u8::try_from(knots.len()).expect("few knots");
    let mut payload = vec![0x05, 0x01, 4 * degree + 1, 4 * count + 1, 0x04];
    payload.extend(f64s(knots));
    payload.extend_from_slice(lane);
    for pole in 0..poles {
        let t = f64::from(u32::try_from(pole).expect("few poles"));
        payload.extend(f64s(&[t, 2.0 * t]));
    }
    payload.extend_from_slice(&[0x05, 0x05]);
    payload.extend(f64s(&[0.0, span, 1.0, 0.0]));
    payload.extend_from_slice(&[0x00, 0x07]);
    payload
}

#[test]
fn a_uniform_class_21_spline_takes_interior_multiplicity_degree_minus_two() {
    for (degree, knots, poles) in [
        (5, vec![0.0, 1.0, 2.0], 9),
        (5, vec![0.0, 1.0, 2.0, 3.0], 12),
        (5, vec![0.0, 1.0, 2.0, 3.0, 4.0, 5.0, 6.0, 7.0, 8.0], 27),
        (3, vec![0.0, 1.0, 2.0], 5),
        (3, vec![0.0, 1.0], 4),
    ] {
        let span = knots[knots.len() - 1];
        let spline = class_21_spline(&class_21_payload(degree, &knots, &[0x01], poles, span))
            .expect("a uniform clamped spline");
        let end = u32::from(degree) + 1;
        let interior = if knots.len() == 2 { end } else { end - 3 };
        let mut expected = vec![interior; knots.len()];
        expected[0] = end;
        expected[knots.len() - 1] = end;
        assert_eq!(spline.multiplicities, expected);
        assert_eq!(spline.poles.len(), poles);
        let last = f64::from(u32::try_from(poles - 1).expect("few poles"));
        assert_eq!(spline.poles[poles - 1].get(), [last, 2.0 * last]);
        assert!(
            class_21_spline(&class_21_payload(degree, &knots, &[0x01], poles - 1, span)).is_none()
        );
    }
}

#[test]
fn an_explicit_class_21_lane_stores_each_multiplicity() {
    let knots = [0.0, 0.5, 2.0];
    let spline = class_21_spline(&class_21_payload(
        3,
        &knots,
        &[0x00, 0x11, 0x0d, 0x11],
        7,
        2.0,
    ))
    .expect("an explicit clamped spline");
    assert_eq!(spline.multiplicities, [4, 3, 4]);
    assert_eq!(spline.poles.len(), 7);
    // The end multiplicities are `degree + 1`, and an interior one is at most `degree`.
    for lane in [[0x00, 0x0d, 0x0d, 0x11], [0x00, 0x11, 0x15, 0x11]] {
        assert!(class_21_spline(&class_21_payload(3, &knots, &lane, 7, 2.0)).is_none());
    }
}

/// Restated `b5 03 27` values after the leading `80`.
fn plane_values(restated: &[u8]) -> Vec<f64> {
    assert_eq!(restated[0], 0x80);
    restated[1..]
        .chunks_exact(8)
        .map(|bytes| f64::from_le_bytes(bytes.try_into().expect("eight bytes")))
        .collect()
}

#[test]
fn a_masked_plane_restores_omitted_components_scales_and_limits() {
    let (cos, sin) = (0.6, 0.8);
    let unbounded = [
        -UNBOUNDED_LIMIT,
        UNBOUNDED_LIMIT,
        -UNBOUNDED_LIMIT,
        UNBOUNDED_LIMIT,
    ];
    let limits = [-4.0, 5.0, -2.0, 3.0];
    for (mask, kept, u, v, bounds, len) in [
        (
            0xee,
            vec![1.0, 1.0],
            [1.0, 0.0, 0.0],
            [0.0, 1.0, 0.0],
            unbounded,
            41,
        ),
        (
            0xc0,
            vec![cos, sin, 0.0, 0.0, 0.0, 1.0],
            [cos, sin, 0.0],
            [0.0, 0.0, 1.0],
            unbounded,
            73,
        ),
        (
            0x5c,
            vec![cos, sin, 1.0],
            [cos, sin, 0.0],
            [0.0, 0.0, 1.0],
            limits,
            81,
        ),
        (
            0x48,
            vec![1.0, 0.0, 0.0, cos, sin],
            [1.0, 0.0, 0.0],
            [0.0, cos, sin],
            limits,
            97,
        ),
        (
            0x40,
            vec![0.0, 0.0, 1.0, cos, sin, 0.0],
            [0.0, 0.0, 1.0],
            [cos, sin, 0.0],
            limits,
            105,
        ),
    ] {
        let mut payload = f64s(&[1.0, 2.0, 3.0]);
        payload.push(mask);
        payload.extend(f64s(&kept));
        if mask & 0x80 == 0 {
            payload.extend(f64s(&limits));
        }
        assert_eq!(payload.len(), len);
        let values = plane_values(&masked_plane(&payload).expect("an orthonormal masked plane"));
        let mut expected = vec![1.0, 2.0, 3.0];
        expected.extend(u);
        expected.extend(v);
        expected.extend([1.0, 1.0]);
        expected.extend(bounds);
        assert_eq!(values, expected, "mask {mask:#04x}");
        assert!(masked_plane(&payload[..len - 8]).is_none());
    }
}

#[test]
fn a_masked_plane_reads_stored_scales_and_rejects_a_non_unit_axis_or_empty_limits() {
    let mut payload = f64s(&[0.0, 0.0, 0.0]);
    payload.push(0xae);
    payload.extend(f64s(&[1.0, 1.0, 2.0, 3.0]));
    let values = plane_values(&masked_plane(&payload).expect("stored scales"));
    assert_eq!(values[9..11], [2.0, 3.0]);

    let mut non_unit = f64s(&[0.0, 0.0, 0.0]);
    non_unit.push(0xee);
    non_unit.extend(f64s(&[1.0, 0.5]));
    assert!(masked_plane(&non_unit).is_none());

    let mut inverted = f64s(&[0.0, 0.0, 0.0]);
    inverted.push(0x6e);
    inverted.extend(f64s(&[1.0, 1.0, 5.0, -4.0, -2.0, 3.0]));
    assert!(masked_plane(&inverted).is_none());
}

#[test]
fn a_class_23_wrapper_restates_its_two_pcurves_as_a_class_25_wrapper() {
    let tail = [0x01, 0x02];
    assert_eq!(
        wrapper_payload(0x23, &[0x05, 0x07], &tail, None),
        Some((0x25, vec![0x82, 0x85, 0x87]))
    );
    assert_eq!(
        wrapper_payload(0x23, &[0x05], &tail, Some([0.0, 1.0])),
        None
    );
    assert_eq!(
        wrapper_payload(0x24, &[0x05], &tail, Some([0.0, 1.0])).map(|(class, _)| class),
        Some(0x24)
    );
}

#[test]
fn a_referenced_line_reads_each_b5_mode_as_one_chart() {
    for (mode, fields, chart) in [
        (
            0x01,
            vec![1.0, 2.0, 0.6, 0.8, -1.0, 3.0],
            [1.0, 2.0, 0.6, 0.8, -1.0, 3.0],
        ),
        (0x05, vec![4.0, -1.0, 3.0], [4.0, 0.0, 0.0, 1.0, -1.0, 3.0]),
        (0x09, vec![4.0, -1.0, 3.0], [0.0, 4.0, 1.0, 0.0, -1.0, 3.0]),
    ] {
        let mut payload = vec![mode];
        payload.extend(f64s(&fields));
        assert_eq!(referenced_line_chart(&payload), Some(chart));
        payload.extend(f64s(&[0.0]));
        assert_eq!(referenced_line_chart(&payload), None);
    }
    let mut still = vec![0x01];
    still.extend(f64s(&[1.0, 2.0, 0.0, 0.0, -1.0, 3.0]));
    assert_eq!(referenced_line_chart(&still), None);
}
