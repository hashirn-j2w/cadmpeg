// SPDX-License-Identifier: Apache-2.0
//! Class-`34` surfaces whose interior poles are a predicted bit stream.

use super::{a5_int, a5_knots, grid_rows, FreeformSurface, A5_NURBS_SURFACE_PART};
use crate::wire::bytes::{f64_le, f64_point};
use crate::wire::records::ConsolidatedFrame;
use cadmpeg_core::decode::View;
use cadmpeg_core::CodecError;
use cadmpeg_ir::features::geometry::FinitePoint3;
use cadmpeg_ir::geometry::nurbs::{NurbsSurface, NurbsSurfaceAxis, NurbsSurfaceLanes};
use cadmpeg_ir::math::Point3;
use cadmpeg_ir::scalar::NonZeroReal;

/// Array marker that selects the packed pole block.
pub(super) const ARRAY_MARKER: u8 = 0x04;
const AXIS_TERMINAL: u8 = 0x01;
const TAIL_LEAD: u8 = 0x36;
const TAIL_POLYNOMIAL: u8 = 0x01;
const TAIL_REQUIRED: u8 = 0x02;
const TAIL_U_SPANS: u8 = 0x20;
const TAIL_V_SPANS: u8 = 0x40;
const LENGTH_BITS: u32 = 6;

/// One parametric direction: degree, distinct knots, and the offset after its
/// terminal byte.
struct Axis {
    degree: u32,
    distinct: Vec<f64>,
    next: usize,
}

fn axis(data: &[u8], mut at: usize, end: usize) -> Option<Axis> {
    let degree = a5_int(*data.get(at)?)?;
    let count = usize::try_from(a5_int(*data.get(at + 1)?)?).ok()?;
    (*data.get(at + 2)? == ARRAY_MARKER).then_some(())?;
    at += 3;
    let knots_end = count.checked_mul(8)?.checked_add(at)?;
    (knots_end < end).then_some(())?;
    let mut distinct = Vec::new();
    for index in 0..count {
        distinct.push(f64_le(data, at + index * 8)?.get());
    }
    (*data.get(knots_end)? == AXIS_TERMINAL).then_some(())?;
    Some(Axis {
        degree,
        distinct,
        next: knots_end + 1,
    })
}

/// Most-significant-bit-first reader over little-endian 64-bit words.
struct WordBits<'a> {
    words: &'a [u8],
    bit: usize,
}

impl WordBits<'_> {
    fn take(&mut self, count: u32) -> Option<u64> {
        let mut value = 0u64;
        for _ in 0..count {
            let word = View::u64_le_at(self.words, self.bit / 64 * 8)?;
            value = value << 1 | word >> (63 - self.bit % 64) & 1;
            self.bit += 1;
        }
        Some(value)
    }

    /// The stream ends inside the last stored word and its unread bits are zero.
    fn closes(&mut self) -> bool {
        let total = self.words.len() * 8;
        if !self.words.len().is_multiple_of(8) || total - self.bit >= 64 {
            return false;
        }
        let rest = u32::try_from(total - self.bit).ok();
        rest.and_then(|rest| self.take(rest)) == Some(0)
    }
}

/// Signed residual: a six-bit length, then a sign bit and the magnitude bits
/// below an implicit leading one.
fn residual(bits: &mut WordBits<'_>) -> Option<i64> {
    let length = u32::try_from(bits.take(LENGTH_BITS)?).ok()?;
    if length == 0 {
        return Some(0);
    }
    let negative = bits.take(1)? == 1;
    let low = bits.take(length - 1)?;
    let magnitude = i64::try_from(1u64 << (length - 1) | low).ok()?;
    Some(if negative { -magnitude } else { magnitude })
}

fn coordinate_bits(point: FinitePoint3) -> [i64; 3] {
    let point = point.get();
    [point.x, point.y, point.z].map(|value| value.to_bits().cast_signed())
}

/// A coordinate whose binary64 prediction has magnitude below this value is
/// stored as its complete IEEE-754 pattern.
const DIRECT_PREDICTION_LIMIT: f64 = 1.0;

fn value(bits: i64) -> f64 {
    f64::from_bits(bits.cast_unsigned())
}

/// Expand the pole block into `u_count` rows of `v_count` poles.
///
/// The block stores row zero and column zero as binary64 triples. Each other
/// coordinate is the wrapping sum `up + left - diagonal` of the neighbouring
/// IEEE-754 bit patterns plus one residual, or one direct 64-bit pattern.
fn poles(block: &[u8], u_count: usize, v_count: usize) -> Option<Vec<FinitePoint3>> {
    let stored = u_count.checked_add(v_count)?.checked_sub(1)?;
    let stream = block.get(stored.checked_mul(24)?..)?;
    let mut bits = WordBits {
        words: stream,
        bit: 0,
    };
    let mut grid = Vec::new();
    for column in 0..v_count {
        grid.push(coordinate_bits(f64_point(block, column * 24)?));
    }
    for row in 1..u_count {
        grid.push(coordinate_bits(f64_point(block, (v_count + row - 1) * 24)?));
        for _ in 1..v_count {
            let at = grid.len();
            let (up, left, diagonal) = (grid[at - v_count], grid[at - 1], grid[at - v_count - 1]);
            let mut point = [0i64; 3];
            for axis in 0..3 {
                let estimate = value(up[axis]) + value(left[axis]) - value(diagonal[axis]);
                if estimate.abs() < DIRECT_PREDICTION_LIMIT {
                    point[axis] = bits.take(64)?.cast_signed();
                    continue;
                }
                // wrapping-exception: pole prediction is modular over the 64-bit IEEE-754 pattern
                let sum = up[axis].wrapping_add(left[axis]);
                // wrapping-exception: pole prediction is modular over the 64-bit IEEE-754 pattern
                let predicted = sum.wrapping_sub(diagonal[axis]);
                // wrapping-exception: pole prediction is modular over the 64-bit IEEE-754 pattern
                point[axis] = predicted.wrapping_add(residual(&mut bits)?);
            }
            grid.push(point);
        }
    }
    bits.closes().then_some(())?;
    grid.into_iter()
        .map(|[x, y, z]| FinitePoint3::new(Point3::new(value(x), value(y), value(z))))
        .collect()
}

/// Weight lane selected by the tail flags.
enum Weights {
    Polynomial,
    Rational(Vec<NonZeroReal>),
}

/// Read the tail after the pole block.
fn tail_weights(tail: &[u8], poles: usize) -> Option<Weights> {
    let &[TAIL_LEAD, flags, ..] = tail else {
        return None;
    };
    let known = TAIL_POLYNOMIAL | TAIL_REQUIRED | TAIL_U_SPANS | TAIL_V_SPANS;
    (flags & TAIL_REQUIRED != 0 && flags & !known == 0).then_some(())?;
    let mut at = 2;
    for spans in [TAIL_U_SPANS, TAIL_V_SPANS] {
        if flags & spans != 0 {
            a5_int(*tail.get(at)?)?;
            at += 1;
        }
    }
    f64_le(tail, at)?;
    f64_le(tail, at + 8)?;
    at += 16;
    if flags & TAIL_POLYNOMIAL != 0 {
        return (at == tail.len()).then_some(Weights::Polynomial);
    }
    (tail.len() == poles.checked_mul(8)?.checked_add(at)?).then_some(())?;
    (0..poles)
        .map(|index| NonZeroReal::new(f64_le(tail, at + index * 8)?.get()))
        .collect::<Option<Vec<_>>>()
        .map(Weights::Rational)
}

/// Decode one packed class-`34` frame. A frame outside the packed grammar
/// yields `None`.
pub(super) fn surface(
    data: &[u8],
    frame: ConsolidatedFrame,
    refusal: &mut crate::nurbs::LaneRefusals,
) -> Result<Option<FreeformSurface>, CodecError> {
    let ConsolidatedFrame {
        pos, payload, end, ..
    } = frame;
    let Some(u) = axis(data, payload, end) else {
        return Ok(None);
    };
    let Some(v) = axis(data, u.next, end) else {
        return Ok(None);
    };
    if !cadmpeg_ir::geometry::nurbs::knots_strictly_increasing(&u.distinct)
        || !cadmpeg_ir::geometry::nurbs::knots_strictly_increasing(&v.distinct)
    {
        return Ok(None);
    }
    let (Some((u_knots, u_count)), Some((v_knots, v_count))) = (
        a5_knots(&u.distinct, u.degree),
        a5_knots(&v.distinct, v.degree),
    ) else {
        return Ok(None);
    };
    let (Ok(u_count), Ok(v_count)) = (usize::try_from(u_count), usize::try_from(v_count)) else {
        return Ok(None);
    };
    let Some(pole_count) = crate::nurbs_surface_control_count(u_count, v_count) else {
        return Ok(None);
    };
    let Some(block_len) = View::u32_le_at(data, v.next).and_then(|len| usize::try_from(len).ok())
    else {
        return Ok(None);
    };
    let block_start = v.next + 4;
    let Some(block_end) = block_start.checked_add(block_len).filter(|at| *at <= end) else {
        return Ok(None);
    };
    let (Some(control_points), Some(weights)) = (
        poles(&data[block_start..block_end], u_count, v_count),
        tail_weights(&data[block_end..end], pole_count),
    ) else {
        return Ok(None);
    };
    let control_points = grid_rows(control_points, v_count)?;
    let weights = match weights {
        Weights::Polynomial => None,
        Weights::Rational(values) => Some(grid_rows(values, v_count)?),
    };
    let geometry = crate::nurbs::give_up_refused(
        NurbsSurface::from_checked_lanes(
            NurbsSurfaceAxis::new(u.degree, u_knots, false),
            NurbsSurfaceAxis::new(v.degree, v_knots, false),
            NurbsSurfaceLanes::new(control_points, weights),
            false,
        ),
        refusal,
        format_args!("packed NURBS surface record at byte {pos}"),
        crate::nurbs::SourceFrame {
            kind: A5_NURBS_SURFACE_PART,
            offset: pos,
            bytes: &data[pos..end],
        },
    );
    Ok(geometry.map(|geometry| FreeformSurface {
        pos,
        identity: None,
        geometry,
    }))
}

#[cfg(test)]
mod tests;
