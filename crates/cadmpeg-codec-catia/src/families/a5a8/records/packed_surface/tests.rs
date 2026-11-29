// SPDX-License-Identifier: Apache-2.0
//! Packed class-`34` surface tests over synthetic frames.

use super::*;
use crate::wire::records::consolidated_records;

/// Most-significant-bit-first writer into little-endian 64-bit words.
#[derive(Default)]
struct BitWriter {
    bits: Vec<bool>,
}

impl BitWriter {
    fn push(&mut self, value: u64, count: u32) {
        for bit in (0..count).rev() {
            self.bits.push(value >> bit & 1 == 1);
        }
    }

    fn residual(&mut self, value: i64) {
        if value == 0 {
            self.push(0, LENGTH_BITS);
            return;
        }
        let magnitude = value.unsigned_abs();
        let length = 64 - magnitude.leading_zeros();
        self.push(u64::from(length), LENGTH_BITS);
        self.push(u64::from(value < 0), 1);
        self.push(magnitude & ((1 << (length - 1)) - 1), length - 1);
    }

    fn words(&self) -> Vec<u8> {
        let mut out = Vec::new();
        for chunk in self.bits.chunks(64) {
            let mut word = 0u64;
            for (index, bit) in chunk.iter().enumerate() {
                word |= u64::from(*bit) << (63 - index);
            }
            out.extend_from_slice(&word.to_le_bytes());
        }
        out
    }
}

fn bits_of(value: f64) -> i64 {
    value.to_bits().cast_signed()
}

/// Pole block for `rows` of equal width, in the stored order.
fn block(rows: &[Vec<[f64; 3]>]) -> Vec<u8> {
    let mut out = Vec::new();
    let stored = rows[0].iter().chain(rows[1..].iter().map(|row| &row[0]));
    for value in stored.flatten() {
        out.extend_from_slice(&value.to_le_bytes());
    }
    let mut writer = BitWriter::default();
    for (above, current) in rows.iter().zip(&rows[1..]) {
        for column in 1..current.len() {
            for axis in 0..3 {
                let (up, left, diagonal) = (
                    above[column][axis],
                    current[column - 1][axis],
                    above[column - 1][axis],
                );
                if (up + left - diagonal).abs() < DIRECT_PREDICTION_LIMIT {
                    writer.push(current[column][axis].to_bits(), 64);
                    continue;
                }
                let predicted = bits_of(up)
                    .wrapping_add(bits_of(left))
                    .wrapping_sub(bits_of(diagonal));
                writer.residual(bits_of(current[column][axis]).wrapping_sub(predicted));
            }
        }
    }
    out.extend(writer.words());
    out
}

fn axis_header(degree: u8, knots: &[f64]) -> Vec<u8> {
    let count = u8::try_from(knots.len()).unwrap();
    let mut out = vec![degree * 4 + 1, count * 4 + 1, ARRAY_MARKER];
    for knot in knots {
        out.extend_from_slice(&knot.to_le_bytes());
    }
    out.push(AXIS_TERMINAL);
    out
}

fn frame(family: u8, axes: [(u8, &[f64]); 2], block: &[u8], tail: &[u8]) -> Vec<u8> {
    let mut payload = axis_header(axes[0].0, axes[0].1);
    payload.extend(axis_header(axes[1].0, axes[1].1));
    payload.extend_from_slice(&u32::try_from(block.len()).unwrap().to_le_bytes());
    payload.extend_from_slice(block);
    payload.extend_from_slice(tail);
    let mut record = vec![family, 0x03, 0x34];
    if family == 0xa5 {
        record.extend_from_slice(&u32::try_from(payload.len()).unwrap().to_le_bytes());
    } else {
        record.push(u8::try_from(payload.len()).unwrap());
    }
    record.push(0x05);
    record.extend(payload);
    record
}

fn polynomial_tail(spans: [f64; 2]) -> Vec<u8> {
    let mut tail = vec![TAIL_LEAD, TAIL_REQUIRED | TAIL_POLYNOMIAL];
    for span in spans {
        tail.extend_from_slice(&span.to_le_bytes());
    }
    tail
}

fn decode(record: &[u8]) -> Vec<FreeformSurface> {
    let records = consolidated_records(record);
    let mut refusal = crate::nurbs::LaneRefusals::new();
    super::super::a5_surfaces_from_records(record, &records, &mut refusal).unwrap()
}

fn pole_rows(surface: &FreeformSurface) -> Vec<Vec<[f64; 3]>> {
    surface
        .geometry
        .control_grid()
        .iter()
        .map(|row| {
            row.iter()
                .map(|point| {
                    let point = point.get();
                    [point.x, point.y, point.z]
                })
                .collect()
        })
        .collect()
}

/// Stored poles `(2,2,4)`, `(3,2,4)`, `(2,3,4)` and one stream word. Every
/// coordinate of the fourth pole has a prediction of magnitude at least one.
fn bilinear_block(stream_word: u64) -> Vec<u8> {
    let mut out = Vec::new();
    for value in [[2.0f64, 2.0, 4.0], [3.0, 2.0, 4.0], [2.0, 3.0, 4.0]].as_flattened() {
        out.extend_from_slice(&value.to_le_bytes());
    }
    out.extend_from_slice(&stream_word.to_le_bytes());
    out
}

#[test]
fn zero_residuals_keep_the_parallelogram_corner() {
    let record = frame(
        0xb2,
        [(1, &[0.0, 1.0]), (1, &[0.0, 1.0])],
        &bilinear_block(0),
        &polynomial_tail([1.0, 1.0]),
    );
    let surfaces = decode(&record);
    assert_eq!(surfaces.len(), 1);
    // bits(3.0) + bits(2.0) - bits(2.0) is bits(3.0) for x and y.
    assert_eq!(
        pole_rows(&surfaces[0]),
        [
            vec![[2.0, 2.0, 4.0], [3.0, 2.0, 4.0]],
            vec![[2.0, 3.0, 4.0], [3.0, 3.0, 4.0]]
        ]
    );
}

#[test]
fn residual_adds_to_the_predicted_bit_pattern() {
    // x and y residuals have length zero. The z residual has length two,
    // sign one, and one low bit: magnitude 0b11, subtracted from bits(4.0).
    let stream = (2u64 << 2 | 0b11) << (64 - 3 * LENGTH_BITS - 2);
    let record = frame(
        0xa5,
        [(1, &[0.0, 1.0]), (1, &[0.0, 1.0])],
        &bilinear_block(stream),
        &polynomial_tail([1.0, 1.0]),
    );
    let surfaces = decode(&record);
    let corner = pole_rows(&surfaces[0])[1][1];
    assert_eq!(corner[2].to_bits(), 4.0f64.to_bits() - 3);
}

#[test]
fn nonzero_bits_after_the_last_residual_refuse_the_frame() {
    let record = frame(
        0xa5,
        [(1, &[0.0, 1.0]), (1, &[0.0, 1.0])],
        &bilinear_block(1),
        &polynomial_tail([1.0, 1.0]),
    );
    assert!(decode(&record).is_empty());
}

#[test]
fn rational_grid_round_trips_mixed_sign_poles_and_weights() {
    let rows: Vec<Vec<[f64; 3]>> = (0..4)
        .map(|row| {
            (0..3)
                .map(|column| {
                    let (u, v) = (f64::from(row), f64::from(column));
                    [
                        u * 1.25 - 2.0,
                        v * 0.5 - u * u * 0.125,
                        -3.0 + u * v * 0.0625,
                    ]
                })
                .collect()
        })
        .collect();
    let weights = [1.0, 0.75, 1.0];
    let mut tail = vec![TAIL_LEAD, TAIL_REQUIRED];
    for span in [2.0f64, 1.0] {
        tail.extend_from_slice(&span.to_le_bytes());
    }
    for _ in 0..4 {
        for weight in weights {
            tail.extend_from_slice(&f64::to_le_bytes(weight));
        }
    }
    let record = frame(
        0xa5,
        [(3, &[0.0, 2.0]), (2, &[0.0, 1.0])],
        &block(&rows),
        &tail,
    );
    let surfaces = decode(&record);
    assert_eq!(surfaces.len(), 1);
    assert_eq!(pole_rows(&surfaces[0]), rows);
    let decoded_weights = surfaces[0].geometry.weights().map(|rows| {
        rows.iter()
            .map(|row| row.iter().map(|weight| weight.get()).collect::<Vec<_>>())
            .collect::<Vec<_>>()
    });
    assert_eq!(decoded_weights, Some(vec![weights.to_vec(); 4]));
    assert_eq!(surfaces[0].geometry.u_degree(), 3);
    assert_eq!(surfaces[0].geometry.v_degree(), 2);
}

#[test]
fn span_count_tail_admits_interior_knots() {
    let rows: Vec<Vec<[f64; 3]>> = (0..5)
        .map(|row| {
            (0..2)
                .map(|column| {
                    [
                        f64::from(row),
                        f64::from(column),
                        f64::from(row * column) * 0.1,
                    ]
                })
                .collect()
        })
        .collect();
    let mut tail = vec![
        TAIL_LEAD,
        TAIL_REQUIRED | TAIL_POLYNOMIAL | TAIL_U_SPANS,
        0x09,
    ];
    for span in [1.0f64, 1.0] {
        tail.extend_from_slice(&span.to_le_bytes());
    }
    let record = frame(
        0xa5,
        [(3, &[0.0, 1.0, 2.0]), (1, &[0.0, 1.0])],
        &block(&rows),
        &tail,
    );
    let surfaces = decode(&record);
    assert_eq!(surfaces.len(), 1);
    assert_eq!(pole_rows(&surfaces[0]), rows);
    assert_eq!(
        surfaces[0].geometry.u_knots().to_vec(),
        [0.0, 0.0, 0.0, 0.0, 1.0, 2.0, 2.0, 2.0, 2.0]
    );
}

#[test]
fn small_prediction_reads_a_direct_pattern() {
    // Stored poles (2,2,0), (3,2,0), (2,3,0): the z prediction is zero, so
    // the z coordinate follows two zero-length residuals as 64 direct bits.
    let direct = (-0.25f64).to_bits();
    let mut block = Vec::new();
    for value in [[2.0f64, 2.0, 0.0], [3.0, 2.0, 0.0], [2.0, 3.0, 0.0]].as_flattened() {
        block.extend_from_slice(&value.to_le_bytes());
    }
    let skip = 2 * LENGTH_BITS;
    block.extend_from_slice(&(direct >> skip).to_le_bytes());
    block.extend_from_slice(&(direct << (64 - skip)).to_le_bytes());
    let record = frame(
        0xa5,
        [(1, &[0.0, 1.0]), (1, &[0.0, 1.0])],
        &block,
        &polynomial_tail([1.0, 1.0]),
    );
    let surfaces = decode(&record);
    assert_eq!(surfaces.len(), 1);
    assert_eq!(pole_rows(&surfaces[0])[1][1], [3.0, 3.0, -0.25]);
}
