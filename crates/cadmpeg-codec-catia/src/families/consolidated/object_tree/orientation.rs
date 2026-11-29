// SPDX-License-Identifier: Apache-2.0
//! Restated pcurve geometry that vertex stations fix: the extent of shared
//! lines and circles, and the direction sign of implied axis lines.

use std::collections::HashMap;

use super::Restatement;

/// Parameter-space geometry of a restated pcurve, as far as a vertex
/// witness needs it.
pub(super) enum UvCurve {
    /// `origin + t * direction`.
    Line {
        origin: [f64; 2],
        direction: [f64; 2],
    },
    /// Arc-length circle `center + radius * (cos(t/radius), sin(t/radius))`.
    Circle { center: [f64; 2], radius: f64 },
    /// Positions at stored parameters.
    Sites(Vec<(f64, [f64; 2])>),
}

/// Relative parameter distance within which a station selects a stored site.
const SITE_PARAMETER_TOLERANCE: f64 = 1.0e-9;

/// Factor by which one sign must fit a witness better than the other.
const SIGN_WITNESS_RATIO: f64 = 10.0;

impl UvCurve {
    fn point(&self, t: f64) -> Option<[f64; 2]> {
        match self {
            Self::Line { origin, direction } => Some([
                direction[0].mul_add(t, origin[0]),
                direction[1].mul_add(t, origin[1]),
            ]),
            Self::Circle { center, radius } => {
                let (sin, cos) = (t / radius).sin_cos();
                Some([
                    radius.mul_add(cos, center[0]),
                    radius.mul_add(sin, center[1]),
                ])
            }
            Self::Sites(sites) => sites
                .iter()
                .find(|(site, _)| (site - t).abs() <= SITE_PARAMETER_TOLERANCE * t.abs().max(1.0))
                .map(|(_, point)| *point),
        }
    }
}

fn distance(a: [f64; 2], b: [f64; 2]) -> f64 {
    (a[0] - b[0]).hypot(a[1] - b[1])
}

/// Agreement of two direction choices at one vertex.
#[derive(Clone, Copy, PartialEq, Eq)]
enum Parity {
    Same,
    Opposite,
}

/// The one choice among `distances` (indexed by choice) that fits clearly
/// better than every other.
fn decisive<const N: usize>(distances: [f64; N]) -> Option<usize> {
    let (best, &nearest) = distances
        .iter()
        .enumerate()
        .min_by(|a, b| a.1.total_cmp(b.1))?;
    distances
        .iter()
        .enumerate()
        .all(|(choice, &distance)| choice == best || nearest * SIGN_WITNESS_RATIO < distance)
        .then_some(best)
}

impl Restatement<'_> {
    /// Extend the interval of each restated line and circle to cover its
    /// vertex stations.
    ///
    /// Collinear edges share one line pcurve, and the stations of each edge
    /// select its own part of the line. The stored interval covers only one
    /// of these parts.
    pub(super) fn widen_intervals_to_stations(&mut self) {
        let mut extents = HashMap::<usize, [f64; 2]>::new();
        for stations in self.incidence_stations.values() {
            for &(curve, station) in stations {
                let Some(&interval) = self.intervals.get(&curve) else {
                    continue;
                };
                let extent = extents.entry(curve).or_insert(interval);
                extent[0] = extent[0].min(station);
                extent[1] = extent[1].max(station);
            }
        }
        for (curve, extent) in extents {
            // Offset of `<t0> <t1>` from the end of the restated payload.
            let offset = match self.uv_curves.get(&curve) {
                Some(UvCurve::Line { .. }) => 16,
                Some(UvCurve::Circle { radius, .. })
                    if extent[1] - extent[0] <= std::f64::consts::TAU * radius =>
                {
                    32
                }
                _ => continue,
            };
            if self.intervals.get(&curve) == Some(&extent) {
                continue;
            }
            let Some(Some(record)) = self.restated.get_mut(&curve) else {
                continue;
            };
            let Some(at) = record.payload.len().checked_sub(offset) else {
                continue;
            };
            let mut fields = Vec::with_capacity(16);
            super::push_f64s(&mut fields, &extent);
            record.payload.splice(at..at + 16, fields);
            self.intervals.insert(curve, extent);
        }
    }

    /// Station point of an implied line with its current (`false`) or
    /// reversed (`true`) direction.
    fn line_point(&self, line: usize, reversed: bool, station: f64) -> Option<[f64; 2]> {
        let Some(UvCurve::Line { origin, direction }) = self.uv_curves.get(&line) else {
            return None;
        };
        let sign = if reversed { -1.0 } else { 1.0 };
        UvCurve::Line {
            origin: *origin,
            direction: direction.map(|component| sign * component),
        }
        .point(station)
    }

    /// Fix the direction sign of the implied axis lines that vertices
    /// witness.
    ///
    /// Every pcurve of one class-`05` vertex roster on one surface reaches
    /// the same parameter-space point at its station. A pcurve whose geometry is
    /// stored fixes the sign of an implied line at that vertex. Two implied
    /// lines at one vertex fix their signs relative to each other, and a
    /// fixed sign propagates along those relations. A group of related
    /// lines with no fixed sign takes the negative axis direction at its
    /// first line and stays implied.
    pub(super) fn orient_implied_lines(&mut self) {
        let mut votes = HashMap::<usize, [usize; 2]>::new();
        let mut relations = HashMap::<usize, Vec<(usize, Parity)>>::new();
        let rosters = self.vertex_rosters.iter().map(|members| {
            members
                .iter()
                .filter_map(|member| self.incidence_stations.get(member))
                .flatten()
                .copied()
                .collect::<Vec<_>>()
        });
        for stations in rosters.collect::<Vec<_>>() {
            for &(line, station) in &stations {
                if !self.implied_directions.contains(&line) {
                    continue;
                }
                let Some(surface) = self.pcurve_surfaces.get(&line) else {
                    continue;
                };
                let (Some(keep), Some(flip)) = (
                    self.line_point(line, false, station),
                    self.line_point(line, true, station),
                ) else {
                    continue;
                };
                for &(witness, witness_station) in &stations {
                    if witness == line
                        || self.pcurve_surfaces.get(&witness) != Some(surface)
                        || !matches!(self.restated.get(&witness), Some(Some(_)))
                    {
                        continue;
                    }
                    if self.implied_directions.contains(&witness) {
                        let (Some(other_keep), Some(other_flip)) = (
                            self.line_point(witness, false, witness_station),
                            self.line_point(witness, true, witness_station),
                        ) else {
                            continue;
                        };
                        let same = distance(keep, other_keep).min(distance(flip, other_flip));
                        let opposite = distance(keep, other_flip).min(distance(flip, other_keep));
                        if let Some(choice) = decisive([same, opposite]) {
                            let parity = if choice == 0 {
                                Parity::Same
                            } else {
                                Parity::Opposite
                            };
                            relations.entry(line).or_default().push((witness, parity));
                        }
                        continue;
                    }
                    let Some(point) = self
                        .uv_curves
                        .get(&witness)
                        .and_then(|curve| curve.point(witness_station))
                    else {
                        continue;
                    };
                    if let Some(choice) = decisive([distance(keep, point), distance(flip, point)]) {
                        votes.entry(line).or_default()[choice] += 1;
                    }
                }
            }
        }
        let mut reversed = HashMap::<usize, bool>::new();
        let mut pending = Vec::new();
        let mut witnessed = Vec::new();
        for (&line, &[keep, flip]) in &votes {
            if keep != flip {
                reversed.insert(line, flip > keep);
                pending.push(line);
                witnessed.push(line);
            }
        }
        let mut lines = relations.keys().copied().collect::<Vec<_>>();
        lines.sort_unstable();
        let mut roots = lines.into_iter();
        loop {
            while let Some(line) = pending.pop() {
                let sense = reversed[&line];
                for &(other, parity) in relations.get(&line).into_iter().flatten() {
                    if reversed.contains_key(&other) {
                        continue;
                    }
                    reversed.insert(other, sense ^ (parity == Parity::Opposite));
                    pending.push(other);
                    if witnessed.contains(&line) {
                        witnessed.push(other);
                    }
                }
            }
            let Some(root) = roots.find(|line| !reversed.contains_key(line)) else {
                break;
            };
            reversed.insert(root, false);
            pending.push(root);
        }
        for line in witnessed {
            self.implied_directions.remove(&line);
        }
        for (line, reverse) in reversed {
            if reverse {
                self.reverse_line(line);
            }
        }
    }

    /// Negate the direction of a restated line `... <u> <v> <du> <dv> <t0> <t1>`.
    fn reverse_line(&mut self, line: usize) {
        let Some(UvCurve::Line { origin, direction }) = self.uv_curves.get_mut(&line) else {
            return;
        };
        *direction = direction.map(|component| -component);
        let fields = [origin[0], origin[1], direction[0], direction[1]];
        let (Some(Some(record)), Some(&[t0, t1])) =
            (self.restated.get_mut(&line), self.intervals.get(&line))
        else {
            return;
        };
        let Some(prefix) = record.payload.len().checked_sub(48) else {
            return;
        };
        record.payload.truncate(prefix);
        super::push_f64s(
            &mut record.payload,
            &[fields[0], fields[1], fields[2], fields[3], t0, t1],
        );
    }
}
