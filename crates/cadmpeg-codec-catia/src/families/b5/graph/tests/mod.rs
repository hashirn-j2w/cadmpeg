use crate::families::b5::graph::B5ObjectStreamPcurve;
use crate::families::b5::graph::B5Pcurve;
use crate::families::b5::graph::B5PcurveParameterization;

fn test_pcurve(object_id: u32, surface: u32) -> B5Pcurve {
    B5Pcurve {
        object_id,
        surface,
        degree: 1,
        distinct_knots: crate::test_support::test_b5::finite_lane(&[0.0, 1.0]),
        multiplicities: vec![2, 2],
        control_points: vec![
            crate::test_support::test_b5::finite_vector([0.0, 0.0]),
            crate::test_support::test_b5::finite_vector([1.0, 0.0]),
        ],
        weights: None,
        parameter_range: None,
        parameterization: B5PcurveParameterization::Native,
        class_21_suffix_scalar: None,
        lifted_endpoints: None,
    }
}

fn object_stream_pcurve(
    surface: u32,
    distinct_knots: Vec<f64>,
    suffix: Option<f64>,
) -> B5ObjectStreamPcurve {
    let distinct_knots = distinct_knots
        .into_iter()
        .map(crate::test_support::test_b5::finite)
        .collect::<Vec<_>>();
    B5ObjectStreamPcurve {
        class: 0x21,
        surface,
        parameter_range: [
            *distinct_knots.first().expect("test knot"),
            *distinct_knots.last().expect("test knot"),
        ],
        class_21_suffix_scalar: suffix.map(crate::test_support::test_b5::positive),
        distinct_knots,
    }
}

fn extended_loop_metadata(metadata_control: u8) -> Vec<u8> {
    let mut bytes = vec![0x03, 0x05, 0x03, 0x01, 0x00, 0xff, 0xff, 0x01, 0x00];
    bytes.push(0x0d);
    for value in [1.0_f64, -2.0, 3.5, 4.25] {
        bytes.extend_from_slice(&value.to_le_bytes());
    }
    bytes.extend_from_slice(&[0x05, 0x05, metadata_control, 0x05, 0x01]);
    for value in [-2.0_f32, 1.0, 3.5, 4.25, -6.75, 5.5] {
        bytes.extend_from_slice(&value.to_le_bytes());
    }
    bytes
}

#[test]
fn terminal_directrix_accepts_matching_wide_finite_spans() {
    let active = crate::test_support::test_b5::increasing([-9.0e307, 9.0e307]);
    let mut pcurve = object_stream_pcurve(
        17,
        vec![-f64::MAX, -1.6e308, -1.4e308, -1.2e308, -9.0e307, 9.0e307],
        None,
    );
    pcurve.class = 0x20;
    let pcurves = std::collections::BTreeMap::from([(31, pcurve)]);
    let directrix = super::terminal_span_directrix(31, active, [0x05, 0x15], &pcurves)
        .expect("matching wide terminal span");
    assert_eq!(directrix.parameter_range().endpoints(), active.endpoints());
}

#[test]
fn a_multi_span_class_21_pcurve_maps_its_knots_onto_the_suffix_span() {
    use crate::test_support::test_b5::{finite_lane, finite_vector, positive};
    let pcurve = super::restated_spline_pcurve(
        7,
        3,
        3,
        (finite_lane(&[2.0, 3.0, 6.0]), vec![4, 1, 4]),
        (0..5)
            .map(|pole| finite_vector([f64::from(pole), 0.0]))
            .collect(),
        positive(8.0),
    )
    .expect("a clamped multi-span pcurve");
    let knots = pcurve
        .distinct_knots
        .iter()
        .map(|knot| knot.get())
        .collect::<Vec<_>>();
    assert_eq!(knots, [0.0, 2.0, 8.0]);
    assert_eq!(pcurve.parameterization, B5PcurveParameterization::Native);
    assert_eq!(
        pcurve
            .parameter_range
            .map(|range| range.map(cadmpeg_ir::scalar::FiniteReal::get)),
        Some([0.0, 8.0])
    );
    assert_eq!(
        pcurve
            .class_21_suffix_scalar
            .map(cadmpeg_ir::scalar::PositiveReal::get),
        Some(8.0)
    );
}

mod analytic;
mod cone;
mod fillet;
mod loops;
mod typed;
mod walk;
