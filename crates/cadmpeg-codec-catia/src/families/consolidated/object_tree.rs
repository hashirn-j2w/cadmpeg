// SPDX-License-Identifier: Apache-2.0
//! Consolidated CGM topology trees restated as object-stream records.
//!
//! A consolidated `CGMGeom` stream stores the B-rep as B-family topology
//! frames whose references are allocation references. Each supported
//! production is restated in the `b5 03` payload grammar, with every
//! reference rewritten to the object id of its target, so the object-stream
//! graph resolver can assemble the faces.

use std::collections::{BTreeMap, HashMap, HashSet};

use cadmpeg_core::CodecError;
use cadmpeg_ir::geometry::nurbs::NurbsSurface;
use cadmpeg_ir::scalar::{FiniteReal, PositiveReal};
use cadmpeg_ir::units::FiniteVector;

use crate::families::a5a8::records::a5_surfaces_from_records;
use crate::families::b5::graph::{restated_jet_pcurve, restated_spline_pcurve, B5Pcurve, B5Record};
use crate::families::consolidated::allocation::AllocationJournal;
use crate::wire::bytes::{
    allocation_reference, compact_int, f64_le, u32_le_24, AllocationReference,
    AllocationReferenceEncoding,
};
use crate::wire::records::{ConsolidatedFamily, ConsolidatedRecord};
use orientation::UvCurve;

/// Object-stream family byte of a restated record.
const B5: u8 = 0xb5;
/// Object-stream family byte of a restated wide record.
const A8: u8 = 0xa8;

/// Restated records of the faces whose complete reference closure has a
/// supported production.
pub(in crate::families) struct ObjectTree {
    /// Restated records in consolidated record order. The object id of a
    /// record is its index in the consolidated record list.
    pub(in crate::families) records: Vec<B5Record>,
    /// Decoded NURBS carriers keyed by object id.
    pub(in crate::families) nurbs_surfaces: BTreeMap<u32, NurbsSurface>,
    /// Decoded class-`20` UV jet pcurves keyed by object id.
    pub(in crate::families) jet_pcurves: BTreeMap<u32, B5Pcurve>,
    /// Consolidated face frames.
    pub(in crate::families) source_faces: usize,
    /// Object ids of the face frames that are not restated.
    pub(in crate::families) unrestated_faces: Vec<u32>,
    /// First unsupported production of each face that is not restated,
    /// keyed by consolidated family and class.
    pub(in crate::families) unsupported: BTreeMap<(ConsolidatedFamily, u8), usize>,
    /// Object ids of restated axis lines that take the implied direction
    /// sign of [`implied_axis`].
    pub(in crate::families) implied_line_directions: Vec<u32>,
}

/// Restate every consolidated face whose reference closure is supported.
pub(in crate::families) fn object_tree(
    data: &[u8],
    records: &[ConsolidatedRecord],
    refusal: &mut crate::nurbs::LaneRefusals,
) -> Result<ObjectTree, CodecError> {
    let mut nurbs = HashMap::new();
    for surface in a5_surfaces_from_records(data, records, refusal)? {
        nurbs.insert(surface.pos, surface.geometry);
    }
    let mut tree = Restatement {
        data,
        records,
        journal: AllocationJournal::new(records),
        nurbs_by_offset: nurbs,
        restated: HashMap::new(),
        nurbs_surfaces: BTreeMap::new(),
        jet_pcurves: BTreeMap::new(),
        unsupported: BTreeMap::new(),
        failure_recorded: false,
        supports: HashMap::new(),
        intervals: HashMap::new(),
        implied_directions: HashSet::new(),
        uv_curves: HashMap::new(),
        pcurve_surfaces: HashMap::new(),
        incidence_stations: HashMap::new(),
        vertex_rosters: Vec::new(),
    };
    tree.supports = tree.pcurve_supports();
    let mut source_faces = 0;
    let mut unrestated_faces = Vec::new();
    for (index, record) in records.iter().enumerate() {
        if record.family() != ConsolidatedFamily::B || record.class() != 0x5f {
            continue;
        }
        source_faces += 1;
        let mut closure = Vec::new();
        tree.failure_recorded = false;
        if tree.face(index, &mut closure).is_none() {
            for index in closure {
                tree.restated.remove(&index);
            }
            unrestated_faces.extend(object_id(index));
        }
    }
    tree.widen_intervals_to_stations();
    tree.orient_implied_lines();
    let mut restated = tree.restated.into_iter().collect::<Vec<_>>();
    restated.sort_by_key(|(index, _)| *index);
    let records = restated
        .into_iter()
        .filter_map(|(_, record)| record)
        .collect::<Vec<_>>();
    let live = records
        .iter()
        .map(|record| record.object_id)
        .collect::<HashSet<_>>();
    let mut nurbs_surfaces = tree.nurbs_surfaces;
    nurbs_surfaces.retain(|object_id, _| live.contains(object_id));
    let mut jet_pcurves = tree.jet_pcurves;
    jet_pcurves.retain(|object_id, _| live.contains(object_id));
    let mut implied_line_directions = tree
        .implied_directions
        .into_iter()
        .filter_map(object_id)
        .filter(|object_id| live.contains(object_id))
        .collect::<Vec<_>>();
    implied_line_directions.sort_unstable();
    Ok(ObjectTree {
        records,
        nurbs_surfaces,
        jet_pcurves,
        source_faces,
        unrestated_faces,
        unsupported: tree.unsupported,
        implied_line_directions,
    })
}

impl ObjectTree {
    /// Source faces, restated faces, and the first unsupported production
    /// of each other face as surface, pcurve, and topology counts.
    pub(in crate::families) fn counts(&self) -> [usize; 5] {
        let mut counts = [
            self.source_faces,
            self.records
                .iter()
                .filter(|record| record.class == 0x5f)
                .count(),
            0,
            0,
            0,
        ];
        for (&(_, class), &count) in &self.unsupported {
            let slot = match class {
                0x27..=0x2d | 0x34 => 2,
                0x18..=0x21 => 3,
                _ => 4,
            };
            counts[slot] += count;
        }
        counts
    }
}

/// Pcurve index, station parameter, and restated station bytes.
type SelectedStation = (usize, (f64, Vec<u8>));

struct Restatement<'a> {
    data: &'a [u8],
    records: &'a [ConsolidatedRecord],
    journal: AllocationJournal<'a>,
    nurbs_by_offset: HashMap<usize, NurbsSurface>,
    /// Restated record per consolidated index; `None` marks a record whose
    /// closure has no supported production.
    restated: HashMap<usize, Option<B5Record>>,
    nurbs_surfaces: BTreeMap<u32, NurbsSurface>,
    jet_pcurves: BTreeMap<u32, B5Pcurve>,
    unsupported: BTreeMap<(ConsolidatedFamily, u8), usize>,
    /// Loop surface of each pcurve that every naming loop agrees on.
    supports: HashMap<usize, usize>,
    /// Restated parameter interval of each pcurve.
    intervals: HashMap<usize, [f64; 2]>,
    /// Line pcurves whose direction sign is implied and not yet witnessed.
    implied_directions: HashSet<usize>,
    /// Parameter-space geometry of each restated pcurve.
    uv_curves: HashMap<usize, UvCurve>,
    /// Support surface of each restated pcurve.
    pcurve_surfaces: HashMap<usize, usize>,
    /// Pcurve stations of each restated class-`06` incidence.
    incidence_stations: HashMap<usize, Vec<(usize, f64)>>,
    /// Incidences of each restated class-`05` vertex roster.
    vertex_rosters: Vec<Vec<usize>>,
    /// Set once the deepest failing production of the current face is counted.
    failure_recorded: bool,
}

/// Object id of a consolidated record index.
fn object_id(index: usize) -> Option<u32> {
    u32::try_from(index).ok()
}

/// Append an object-stream positional reference token naming `id`.
fn push_ref(out: &mut Vec<u8>, id: u32) -> Option<()> {
    match id {
        0..=0x7f => out.push(0x80 | u8::try_from(id).ok()?),
        0x80..=0xff => out.extend_from_slice(&[0x08, u8::try_from(id).ok()?]),
        0x100..=0xffff => {
            out.push(0x18);
            out.extend_from_slice(&u16::try_from(id).ok()?.to_le_bytes());
        }
        0x1_0000..=0xff_ffff => {
            out.push(0x38);
            out.extend_from_slice(&id.to_le_bytes()[..3]);
        }
        _ => return None,
    }
    Some(())
}

/// Append the one-byte cardinality `80+n`.
fn push_count(out: &mut Vec<u8>, count: usize) -> Option<()> {
    out.push(0x80 + u8::try_from(count).ok().filter(|count| *count < 0x80)?);
    Some(())
}

/// Append the compact unsigned integer `4n+1` for `n < 64`.
fn push_compact(out: &mut Vec<u8>, value: u32) -> Option<()> {
    out.push(u8::try_from(value).ok().filter(|value| *value < 64)? * 4 + 1);
    Some(())
}

impl<'a> Restatement<'a> {
    fn class(&self, index: usize) -> Option<(ConsolidatedFamily, u8)> {
        let record = self.records.get(index)?;
        Some((record.family(), record.class()))
    }

    fn payload(&self, index: usize) -> Option<&'a [u8]> {
        self.data.get(self.records.get(index)?.payload()?)
    }

    /// Read `count` allocation references at `*at` and resolve them.
    fn references(
        &self,
        origin: usize,
        payload: &[u8],
        at: &mut usize,
        count: usize,
    ) -> Option<Vec<usize>> {
        (0..count)
            .map(|_| {
                let reference = allocation_reference(payload, at)?;
                self.journal.resolve_reference(origin, reference)
            })
            .collect()
    }

    /// Read a `80+n` cardinality and its references.
    fn counted(&self, origin: usize, payload: &[u8], at: &mut usize) -> Option<Vec<usize>> {
        let count = usize::from(payload.get(*at)?.checked_sub(0x80).filter(|n| *n < 0x40)?);
        *at += 1;
        self.references(origin, payload, at, count)
    }

    /// Read the reference lane of a class-`62` loop: `80+n` in the B family
    /// and `08 <n:u8>` in the A family, then `n` references.
    fn loop_references(&self, index: usize, at: &mut usize) -> Option<Vec<usize>> {
        let (family, class) = self.class(index)?;
        (class == 0x62).then_some(())?;
        let payload = self.payload(index)?;
        let count = match family {
            ConsolidatedFamily::B => {
                usize::from(payload.get(*at)?.checked_sub(0x80).filter(|n| *n < 0x40)?)
            }
            ConsolidatedFamily::A => {
                (payload.get(*at)? == &0x08).then_some(())?;
                *at += 1;
                usize::from(*payload.get(*at)?)
            }
        };
        *at += 1;
        self.references(index, payload, at, count)
    }

    /// Record a restated record, or the failure of its production.
    fn settle(
        &mut self,
        index: usize,
        closure: &mut Vec<usize>,
        record: Option<(u8, u8, Vec<u8>)>,
    ) -> Option<()> {
        let restated = record.and_then(|(family, class, payload)| {
            Some(B5Record {
                offset: self.records.get(index)?.byte_offset(),
                family,
                class,
                object_id: object_id(index)?,
                payload,
            })
        });
        let ok = restated.is_some();
        if !ok && !self.failure_recorded {
            self.failure_recorded = true;
            if let Some(key) = self.class(index) {
                *self.unsupported.entry(key).or_default() += 1;
            }
        }
        self.restated.insert(index, restated);
        closure.push(index);
        ok.then_some(())
    }

    /// Restate once; a repeated visit returns whether the record was restated.
    fn visited(&mut self, index: usize) -> Option<bool> {
        let restated = self.restated.get(&index)?.is_some();
        // A settled failure was counted where it first occurred.
        self.failure_recorded |= !restated;
        Some(restated)
    }

    fn face(&mut self, index: usize, closure: &mut Vec<usize>) -> Option<()> {
        if let Some(restated) = self.visited(index) {
            return restated.then_some(());
        }
        let record = self.face_payload(index, closure);
        self.settle(index, closure, record.map(|payload| (B5, 0x5f, payload)))
    }

    fn face_payload(&mut self, index: usize, closure: &mut Vec<usize>) -> Option<Vec<u8>> {
        let payload = self.payload(index)?;
        let mut at = 0;
        let references = self.counted(index, payload, &mut at)?;
        let &[terminal] = payload.get(at..)? else {
            return None;
        };
        matches!(terminal, 0x03 | 0x05).then_some(())?;
        let (&surface, loops) = references.split_first()?;
        (!loops.is_empty()).then_some(())?;
        self.surface(surface, closure)?;
        for &loop_index in loops {
            self.loop_(loop_index, surface, terminal == 0x03, closure)?;
        }
        let mut out = Vec::new();
        push_count(&mut out, references.len())?;
        for &reference in &references {
            push_ref(&mut out, object_id(reference)?)?;
        }
        out.push(terminal);
        Some(out)
    }

    fn loop_(
        &mut self,
        index: usize,
        surface: usize,
        face_reversed: bool,
        closure: &mut Vec<usize>,
    ) -> Option<()> {
        if let Some(restated) = self.visited(index) {
            return restated.then_some(());
        }
        let record = self.loop_payload(index, surface, face_reversed, closure);
        let family = record
            .as_ref()
            .map_or(B5, |payload| if payload.len() > 0xff { A8 } else { B5 });
        self.settle(
            index,
            closure,
            record.map(|payload| (family, 0x62, payload)),
        )
    }

    /// Restate a loop of a face; `face_reversed` holds for face terminal
    /// `03`.
    ///
    /// The members run against the face when the face terminal is `03`, and
    /// also when sense bit `80` is set on a loop whose cycle alone fixes the
    /// edge senses. The stored sense bits that choose the senses of other
    /// loops include bit `80`. Members that run against the face are
    /// restated in reverse order and sense.
    fn loop_payload(
        &mut self,
        index: usize,
        surface: usize,
        face_reversed: bool,
        closure: &mut Vec<usize>,
    ) -> Option<Vec<u8>> {
        let payload = self.payload(index)?;
        let mut at = 0;
        let references = self.loop_references(index, &mut at)?;
        let (&loop_surface, members) = references.split_last()?;
        (loop_surface == surface && !members.is_empty() && members.len() % 2 == 0).then_some(())?;
        let edge_count = members.len() / 2;
        (usize::from(payload.get(at)?.checked_sub(0x80)?) == edge_count).then_some(())?;
        let sense = *payload.get(at + 1)?;
        let packed = payload.get(at + 2..at + 2 + (3 * edge_count).div_ceil(8))?;
        let mut vertices = Vec::with_capacity(edge_count);
        for member in members.chunks_exact(2) {
            self.pcurve(member[0], surface, closure)?;
            vertices.push(self.edge(member[1], closure)?);
        }
        let senses = loop_edge_reversal(&vertices, packed, sense)?;
        let backward = face_reversed != (sense & 0x80 != 0 && !senses.stored);
        let mut reversed = senses.reversed;
        let mut members = members.chunks_exact(2).collect::<Vec<_>>();
        if backward {
            members.reverse();
            reversed.reverse();
            for reversed in &mut reversed {
                *reversed = !*reversed;
            }
        }
        let mut out = Vec::new();
        push_ref(&mut out, u32::try_from(references.len()).ok()?)?;
        for &reference in members.into_iter().flatten() {
            push_ref(&mut out, object_id(reference)?)?;
        }
        push_ref(&mut out, object_id(loop_surface)?)?;
        push_count(&mut out, edge_count)?;
        out.push(if sense & 0x80 == 0 { 0x05 } else { 0x03 });
        out.push(if sense & 0x10 == 0 { 0x05 } else { 0x03 });
        out.push(0x03);
        for reversed in reversed {
            let sign: i16 = if reversed { -1 } else { 1 };
            for control in [sign, -sign, sign] {
                out.extend_from_slice(&control.to_le_bytes());
            }
        }
        out.push(0x01);
        Some(out)
    }

    /// Restate an edge and return its ordered vertex identities.
    fn edge(&mut self, index: usize, closure: &mut Vec<usize>) -> Option<[usize; 2]> {
        (self.class(index)? == (ConsolidatedFamily::B, 0x5e)).then_some(())?;
        let payload = self.payload(index)?;
        let mut at = 0;
        let references = self.references(index, payload, &mut at, 5)?;
        let vertices = [references[1], references[2]];
        if let Some(restated) = self.visited(index) {
            return restated.then_some(vertices);
        }
        let record = (|| {
            let &[terminal] = payload.get(at..)? else {
                return None;
            };
            matches!(
                terminal,
                0x01 | 0x02 | 0x21 | 0x22 | 0x25 | 0x26 | 0x29 | 0x2a
            )
            .then_some(())?;
            self.wrapper(references[0], closure)?;
            for &vertex in &vertices {
                self.vertex(vertex, closure)?;
            }
            for &incidence in &references[3..] {
                self.incidence(incidence, closure)?;
            }
            let mut out = vec![0x85];
            for &reference in &references {
                push_ref(&mut out, object_id(reference)?)?;
            }
            out.push(terminal);
            Some(out)
        })();
        self.settle(index, closure, record.map(|payload| (B5, 0x5e, payload)))?;
        Some(vertices)
    }

    fn vertex(&mut self, index: usize, closure: &mut Vec<usize>) -> Option<()> {
        if let Some(restated) = self.visited(index) {
            return restated.then_some(());
        }
        let record = (|| {
            (self.class(index)? == (ConsolidatedFamily::B, 0x5d)).then_some(())?;
            let payload = self.payload(index)?;
            let (roster, terminal) = match *payload {
                [0x0e, _, _, _, terminal] => {
                    let reference = AllocationReference {
                        value: u32_le_24(payload, 1)?,
                        encoding: AllocationReferenceEncoding::TaggedU24,
                    };
                    (self.journal.resolve_reference(index, reference)?, terminal)
                }
                _ => {
                    let mut at = 0;
                    let [roster] = self.references(index, payload, &mut at, 1)?[..] else {
                        return None;
                    };
                    let &[terminal] = payload.get(at..)? else {
                        return None;
                    };
                    (roster, terminal)
                }
            };
            matches!(terminal, 0x00 | 0x04).then_some(())?;
            self.roster(roster, closure)?;
            let mut out = vec![0x81];
            push_ref(&mut out, object_id(roster)?)?;
            out.push(terminal);
            Some(out)
        })();
        self.settle(index, closure, record.map(|payload| (B5, 0x5d, payload)))
    }

    fn roster(&mut self, index: usize, closure: &mut Vec<usize>) -> Option<()> {
        if let Some(restated) = self.visited(index) {
            return restated.then_some(());
        }
        let record = (|| {
            (self.class(index)? == (ConsolidatedFamily::B, 0x05)).then_some(())?;
            let payload = self.payload(index)?;
            let mut at = 0;
            let members = self.counted(index, payload, &mut at)?;
            (at == payload.len() && !members.is_empty()).then_some(())?;
            for &member in &members {
                self.incidence(member, closure)?;
            }
            self.vertex_rosters.push(members.clone());
            let mut out = Vec::new();
            push_count(&mut out, members.len())?;
            for &member in &members {
                push_ref(&mut out, object_id(member)?)?;
            }
            Some(out)
        })();
        self.settle(index, closure, record.map(|payload| (B5, 0x05, payload)))
    }

    /// Restate a class-`06` incidence as `<80+n> curve{n} <80+n>
    /// (<f64le> <compact>){n}`.
    ///
    /// Explicit incidences store `(<f64le> <compact>){n}` for every reference;
    /// selector incidences code their stations (see `selected_stations`).
    /// The restated incidence keeps the pcurve stations; the edge-curve
    /// wrapper's station does not enter it.
    fn incidence(&mut self, index: usize, closure: &mut Vec<usize>) -> Option<()> {
        if let Some(restated) = self.visited(index) {
            return restated.then_some(());
        }
        let record = (|| {
            (self.class(index)? == (ConsolidatedFamily::B, 0x06)).then_some(())?;
            let payload = self.payload(index)?;
            let mut at = 0;
            let curves = self.counted(index, payload, &mut at)?;
            for &curve in &curves {
                self.curve(curve, closure)?;
            }
            let stations = explicit_stations(payload.get(at..)?, curves.len())
                .map(|stations| curves.iter().copied().zip(stations).collect::<Vec<_>>())
                .or_else(|| {
                    let tail = payload.get(at..)?;
                    self.selected_stations(&curves, tail, true)
                        .or_else(|| self.selected_stations(&curves, tail, false))
                });
            let stations = stations?;
            (!stations.is_empty()).then_some(())?;
            self.incidence_stations.insert(
                index,
                stations
                    .iter()
                    .map(|(curve, (parameter, _))| (*curve, *parameter))
                    .collect(),
            );
            let mut out = Vec::new();
            push_count(&mut out, stations.len())?;
            for (curve, _) in &stations {
                push_ref(&mut out, object_id(*curve)?)?;
            }
            push_count(&mut out, stations.len())?;
            for (_, (parameter, arc)) in &stations {
                out.extend_from_slice(&parameter.to_le_bytes());
                out.extend_from_slice(arc);
            }
            Some(out)
        })();
        self.settle(index, closure, record.map(|payload| (B5, 0x06, payload)))
    }

    /// Pcurve stations of a selector incidence.
    ///
    /// The selector byte gives each reference a two-bit code: `1` selects the
    /// interval end, `2` the start, and `0` an explicit `f64` station, stored
    /// after the selector in reference order. Of two references, bits `0-1`
    /// code the first and bits `2-3` the second. Of three, bits `4-5`, `2-3`
    /// and `0-1` code them in order. Of four, bits `2-3` and `0-1` code the
    /// second and third and a second byte codes the fourth. Bit `80` gives
    /// the first reference no station. An explicit station is followed by a
    /// compact control when `controlled` holds; the two layouts differ in
    /// length, so at most one consumes the tail.
    fn selected_stations(
        &self,
        curves: &[usize],
        tail: &[u8],
        controlled: bool,
    ) -> Option<Vec<SelectedStation>> {
        let (&selector, rest) = tail.split_first()?;
        let unstationed_first = selector & 0x80 != 0;
        let (codes, explicit) = match curves.len() {
            2 => (vec![selector & 0x03, selector >> 2 & 0x03], rest),
            3 => (
                vec![selector >> 4 & 0x03, selector >> 2 & 0x03, selector & 0x03],
                rest,
            ),
            4 => {
                let (&second, explicit) = rest.split_first()?;
                (unstationed_first && selector & 0x30 == 0 && second < 0x04).then_some(())?;
                (
                    vec![0x00, selector >> 2 & 0x03, selector & 0x03, second],
                    explicit,
                )
            }
            _ => return None,
        };
        let mut at = 0;
        let mut stations = Vec::new();
        for (slot, (&curve, &code)) in curves.iter().zip(&codes).enumerate() {
            let station = match code {
                0x01 | 0x02 => None,
                0x00 if slot == 0 && unstationed_first => continue,
                0x00 => {
                    let parameter = f64_le(explicit, at)?.get();
                    at += 8;
                    if controlled {
                        let control_start = at;
                        compact_int(explicit, &mut at)?;
                        Some((parameter, explicit.get(control_start..at)?.to_vec()))
                    } else {
                        Some((parameter, vec![0x01]))
                    }
                }
                _ => return None,
            };
            if matches!(self.class(curve)?, (_, 0x23..=0x25)) {
                continue;
            }
            let [start, end] = *self.intervals.get(&curve)?;
            let station =
                station.unwrap_or_else(|| (if code == 0x01 { end } else { start }, vec![0x01]));
            stations.push((curve, station));
        }
        (at == explicit.len()).then_some(stations)
    }

    /// The loop surface of every pcurve named by a loop. A pcurve named by
    /// loops on different surfaces has no support.
    fn pcurve_supports(&self) -> HashMap<usize, usize> {
        let mut supports = HashMap::new();
        let mut conflicting = HashSet::new();
        for index in 0..self.records.len() {
            let mut at = 0;
            let Some(references) = self.loop_references(index, &mut at) else {
                continue;
            };
            let Some((&surface, members)) = references.split_last() else {
                continue;
            };
            for member in members.chunks_exact(2) {
                if *supports.entry(member[0]).or_insert(surface) != surface {
                    conflicting.insert(member[0]);
                }
            }
        }
        supports.retain(|pcurve, _| !conflicting.contains(pcurve));
        supports
    }

    /// Restate an incidence member: a pcurve or an edge-curve wrapper.
    fn curve(&mut self, index: usize, closure: &mut Vec<usize>) -> Option<()> {
        match self.class(index)? {
            (_, 0x23..=0x25) => self.wrapper(index, closure),
            (ConsolidatedFamily::B, 0x18 | 0x19) | (_, 0x20 | 0x21) => {
                if let Some(restated) = self.visited(index) {
                    return restated.then_some(());
                }
                let support = self.supports.get(&index).copied().or_else(|| {
                    self.pcurve_support(index).filter(|&support| {
                        matches!(self.class(support), Some((_, 0x27..=0x2d | 0x34)))
                    })
                });
                match support {
                    Some(surface) => self.pcurve(index, surface, closure),
                    None => self.settle(index, closure, None),
                }
            }
            _ => None,
        }
    }

    /// Restate an edge-curve wrapper and its pcurves.
    fn wrapper(&mut self, index: usize, closure: &mut Vec<usize>) -> Option<()> {
        if let Some(restated) = self.visited(index) {
            return restated.then_some(());
        }
        let record = (|| {
            let (_, class) = self.class(index)?;
            (0x23..=0x25).contains(&class).then_some(())?;
            let payload = self.payload(index)?;
            let mut at = 0;
            let pcurves = self.counted(index, payload, &mut at)?;
            for &pcurve in &pcurves {
                self.curve(pcurve, closure)?;
            }
            let ids = pcurves
                .iter()
                .map(|&pcurve| object_id(pcurve))
                .collect::<Option<Vec<_>>>()?;
            let interval = pcurves
                .first()
                .and_then(|pcurve| self.intervals.get(pcurve))
                .copied();
            let (class, out) = wrapper_payload(class, &ids, payload.get(at..)?, interval)?;
            Some((B5, class, out))
        })();
        self.settle(index, closure, record)
    }

    /// The surface named by a pcurve's leading support reference.
    fn pcurve_support(&self, index: usize) -> Option<usize> {
        let payload = self.payload(index)?;
        let mut at = 0;
        let [support] = self.references(index, payload, &mut at, 1)?[..] else {
            return None;
        };
        Some(support)
    }

    fn pcurve(&mut self, index: usize, surface: usize, closure: &mut Vec<usize>) -> Option<()> {
        if let Some(restated) = self.visited(index) {
            return restated.then_some(());
        }
        let record = match self.class(index)? {
            (_, 0x21) => self.bezier_pcurve(index, surface),
            (ConsolidatedFamily::B, 0x18) => self.line_pcurve(index, surface),
            (ConsolidatedFamily::B, 0x19) => self.circle_pcurve(index, surface),
            (_, 0x20) => self.jet_pcurve(index, surface),
            _ => None,
        };
        if record.is_some() {
            self.pcurve_surfaces.insert(index, surface);
        }
        self.settle(index, closure, record)
    }

    /// Read the `b5 03 18` line form `<support> <mode> <fields>` whose support
    /// reference names `surface`.
    fn referenced_line(&self, index: usize, surface: usize) -> Option<[f64; 6]> {
        let payload = self.payload(index)?;
        let mut at = 0;
        (self.references(index, payload, &mut at, 1)?[..] == [surface]).then_some(())?;
        referenced_line_chart(payload.get(at..)?)
    }

    /// Restate a line pcurve `<support> <mode> <fields>` or `<operand>
    /// <control> <lane>` (§6.4) as the `b5 03 18` mode-`01` line `81 surface 01 <u> <v> <du> <dv> <t0> <t1>`.
    fn line_pcurve(&mut self, index: usize, surface: usize) -> Option<(u8, u8, Vec<u8>)> {
        let payload = self.payload(index)?;
        let [u, v, du, dv, t0, t1] = if let Some(chart) = self.referenced_line(index, surface) {
            chart
        } else {
            let mut at = 0;
            compact_int(payload, &mut at)?;
            let control = *payload.get(at)?;
            let lane = crate::wire::bytes::finite_f64_lane(payload.get(at + 1..)?)?
                .into_iter()
                .map(FiniteReal::get)
                .collect::<Vec<_>>();
            let chart = line_chart(control, &lane)?;
            if matches!(control, 0x40 | 0x48 | 0x80 | 0x88) {
                self.implied_directions.insert(index);
            }
            chart
        };
        (t0 < t1).then_some(())?;
        self.intervals.insert(index, [t0, t1]);
        self.uv_curves.insert(
            index,
            UvCurve::Line {
                origin: [u, v],
                direction: [du, dv],
            },
        );
        let mut out = vec![0x81];
        push_ref(&mut out, object_id(surface)?)?;
        out.push(0x01);
        push_f64s(&mut out, &[u, v, du, dv, t0, t1]);
        Some((B5, 0x18, out))
    }

    /// Restate a circle pcurve `<operand> <cu> <cv> <r> <t0> <t1> 01 <phase>`
    /// as the `b5 03 19` circle `81 surface <cu> <cv> 05 05 <r> <t0> <t1> <1>
    /// <phase>`. Control `01` is the positive orientation.
    fn circle_pcurve(&mut self, index: usize, surface: usize) -> Option<(u8, u8, Vec<u8>)> {
        let payload = self.payload(index)?;
        let mut at = 0;
        compact_int(payload, &mut at)?;
        let fields = payload.get(at..)?;
        (fields.len() == 49 && fields.get(40) == Some(&0x01)).then_some(())?;
        let [center_u, center_v, radius, t0, t1] =
            crate::wire::bytes::read_f64_array::<5>(fields, 0)?.map(FiniteReal::get);
        let phase = f64_le(fields, 41)?.get();
        (radius > 0.0 && t0 < t1).then_some(())?;
        self.intervals.insert(index, [t0, t1]);
        self.uv_curves.insert(
            index,
            UvCurve::Circle {
                center: [center_u, center_v],
                radius,
            },
        );
        let mut out = vec![0x81];
        push_ref(&mut out, object_id(surface)?)?;
        push_f64s(&mut out, &[center_u, center_v]);
        out.extend_from_slice(&[0x05, 0x05]);
        push_f64s(&mut out, &[radius, t0, t1, 1.0, phase]);
        Some((B5, 0x19, out))
    }

    /// Restate a class-`20` UV jet as an `a8 03 20` record whose decoded
    /// pcurve is kept beside it.
    fn jet_pcurve(&mut self, index: usize, surface: usize) -> Option<(u8, u8, Vec<u8>)> {
        let record = self.records.get(index)?;
        let jet = crate::wire::records::owned_pcurve_from_record(self.data, record)?;
        let object = object_id(index)?;
        let pcurve = restated_jet_pcurve(object, object_id(surface)?, &jet)?;
        self.intervals.insert(index, jet.range.endpoints());
        self.uv_curves.insert(
            index,
            UvCurve::Sites(
                jet.sites
                    .iter()
                    .map(|site| (site.knot.get(), site.point.get()))
                    .collect(),
            ),
        );
        self.jet_pcurves.insert(object, pcurve);
        Some((A8, 0x20, self.payload(index)?.to_vec()))
    }

    /// Restates a class-`21` pcurve. A single clamped span becomes a `b5 03
    /// 21` record; several spans decode into `jet_pcurves` behind an `a8 03
    /// 20` placeholder, with occurrence stations on `[0, span]`.
    fn bezier_pcurve(&mut self, index: usize, surface: usize) -> Option<(u8, u8, Vec<u8>)> {
        (self.pcurve_support(index)? == surface).then_some(())?;
        let payload = self.payload(index)?;
        let spline = class_21_spline(payload)?;
        let pole_bytes = spline.poles.len().checked_mul(16)?;
        let poles_and_suffix = payload.get(spline.poles_at..)?;
        let span = f64_le(poles_and_suffix, pole_bytes + 10)?;
        let [k0, k1] = [spline.knots.first()?, spline.knots.last()?].map(|knot| knot.get());
        let first = spline.poles.first()?.get();
        let last = spline.poles.last()?.get();
        self.intervals.insert(index, [0.0, span.get()]);
        let degree = spline.degree;
        if spline.knots.len() == 2 {
            self.uv_curves
                .insert(index, UvCurve::Sites(vec![(k0, first), (k1, last)]));
            let mut out = vec![0x81];
            push_ref(&mut out, object_id(surface)?)?;
            out.push(0x01);
            push_compact(&mut out, degree)?;
            out.extend_from_slice(&[0x01, 0x01]);
            push_compact(&mut out, 2)?;
            out.push(0x01);
            push_f64s(&mut out, &[k0, k1]);
            push_compact(&mut out, degree + 1)?;
            push_compact(&mut out, degree + 1)?;
            out.extend_from_slice(poles_and_suffix);
            return Some((B5, 0x21, out));
        }
        let object = object_id(index)?;
        let pcurve = restated_spline_pcurve(
            object,
            object_id(surface)?,
            degree,
            (spline.knots, spline.multiplicities),
            spline.poles,
            PositiveReal::new(span.get())?,
        )?;
        self.uv_curves.insert(
            index,
            UvCurve::Sites(vec![(0.0, first), (span.get(), last)]),
        );
        self.jet_pcurves.insert(object, pcurve);
        Some((A8, 0x20, payload.to_vec()))
    }

    fn surface(&mut self, index: usize, closure: &mut Vec<usize>) -> Option<()> {
        if let Some(restated) = self.visited(index) {
            return restated.then_some(());
        }
        let record = (|| {
            let record = self.records.get(index)?;
            let payload = self.payload(index)?;
            match (record.family(), record.class()) {
                (_, 0x34) => {
                    let surface = self.nurbs_by_offset.get(&record.byte_offset())?.clone();
                    self.nurbs_surfaces.insert(object_id(index)?, surface);
                    Some((A8, 0x34, payload.to_vec()))
                }
                (ConsolidatedFamily::B, 0x27) => Some((
                    B5,
                    0x27,
                    packed_plane(payload)
                        .or_else(|| bounded_plane(payload))
                        .or_else(|| masked_plane(payload))?,
                )),
                (ConsolidatedFamily::B, 0x28) => Some((B5, 0x28, packed_cylinder(payload)?)),
                (ConsolidatedFamily::B, class @ 0x29..=0x2b) => {
                    let mut out = vec![0x80];
                    out.extend_from_slice(payload);
                    Some((B5, class, out))
                }
                _ => None,
            }
        })();
        self.settle(index, closure, record)
    }
}

/// Restate a bounded plane `a4 20 <origin:3> <u_x> <u_z> <v_x> <v_z> <u0>
/// <u1> <v0> <v1>` as the `b5 03 27` payload. Control `20` omits the Y
/// component of both chart directions. The directions are orthonormal and
/// both intervals increase.
fn bounded_plane(payload: &[u8]) -> Option<Vec<u8>> {
    let mut view = cadmpeg_core::decode::View::over_retained(payload);
    (view.take(2)? == [0xa4, 0x20]).then_some(())?;
    let mut fields = [0.0; 11];
    for field in &mut fields {
        *field = view.f64_le().filter(|value| value.is_finite())?;
    }
    view.is_empty().then_some(())?;
    let [x, y, z, u_x, u_z, v_x, v_z, u0, u1, v0, v1] = fields;
    let unit = |a: f64, b: f64| (a.hypot(b) - 1.0).abs() <= PLANE_FRAME_TOLERANCE;
    (unit(u_x, u_z)
        && unit(v_x, v_z)
        && u_x.mul_add(v_x, u_z * v_z).abs() <= PLANE_FRAME_TOLERANCE
        && u0 < u1
        && v0 < v1)
        .then_some(())?;
    let mut out = vec![0x80];
    push_f64s(
        &mut out,
        &[
            x, y, z, u_x, 0.0, u_z, v_x, 0.0, v_z, 1.0, 1.0, u0, u1, v0, v1,
        ],
    );
    Some(out)
}

/// Restate a masked plane `<origin:3f64> <mask:u8> <kept u, v> [<scales:2f64>]
/// [<limits:4f64>]` as the `b5 03 27` payload. Mask bits 0-2 omit U X/Y/Z and
/// bits 3-5 omit V X/Y/Z as zero. Bit 6 omits the two scales as `1`; bit 7
/// omits the limits, which gives the unbounded chart.
fn masked_plane(payload: &[u8]) -> Option<Vec<u8>> {
    let mut view = cadmpeg_core::decode::View::over_retained(payload);
    let mut origin = [0.0; 3];
    for component in &mut origin {
        *component = view.f64_le()?;
    }
    let mask = u16::from(view.u8()?);
    let u = masked_components(&mut view, mask, false)?;
    let v = masked_components(&mut view, mask >> 3, false)?;
    let scales = if mask & 0x40 == 0 {
        [view.f64_le()?, view.f64_le()?]
    } else {
        [1.0, 1.0]
    };
    let limits = if mask & 0x80 == 0 {
        [
            view.f64_le()?,
            view.f64_le()?,
            view.f64_le()?,
            view.f64_le()?,
        ]
    } else {
        [
            -UNBOUNDED_LIMIT,
            UNBOUNDED_LIMIT,
            -UNBOUNDED_LIMIT,
            UNBOUNDED_LIMIT,
        ]
    };
    view.is_empty().then_some(())?;
    let dot = |a: [f64; 3], b: [f64; 3]| a[0].mul_add(b[0], a[1].mul_add(b[1], a[2] * b[2]));
    let unit = |a: [f64; 3]| (dot(a, a).sqrt() - 1.0).abs() <= PLANE_FRAME_TOLERANCE;
    let [u0, u1, v0, v1] = limits;
    (origin
        .iter()
        .chain(&u)
        .chain(&v)
        .chain(&scales)
        .chain(&limits)
        .all(|x| x.is_finite())
        && unit(u)
        && unit(v)
        && dot(u, v).abs() <= PLANE_FRAME_TOLERANCE
        && scales.iter().all(|&scale| scale > 0.0)
        && u0 < u1
        && v0 < v1)
        .then_some(())?;
    let mut out = vec![0x80];
    for values in [&origin[..], &u, &v, &scales, &limits] {
        push_f64s(&mut out, values);
    }
    Some(out)
}

/// Deviation from unit length and orthogonality that a stored plane frame
/// admits.
const PLANE_FRAME_TOLERANCE: f64 = 1.0e-9;

/// Half-width of the parameter interval that the consolidated format stores
/// for an unbounded chart direction.
const UNBOUNDED_LIMIT: f64 = 1.0e7;

/// Read the components a bit mask does not omit: an omitted component is
/// zero, and `implied_unit` replaces the first component the mask keeps with
/// an implied `1`.
fn masked_components(
    view: &mut cadmpeg_core::decode::View<'_>,
    omitted: u16,
    implied_unit: bool,
) -> Option<[f64; 3]> {
    let mut components = [0.0; 3];
    let mut implied = implied_unit;
    for (bit, component) in components.iter_mut().enumerate() {
        if omitted >> bit & 1 == 1 {
            continue;
        }
        *component = if implied {
            implied = false;
            1.0
        } else {
            view.f64_le()?
        };
    }
    Some(components)
}

fn push_f64s(out: &mut Vec<u8>, values: &[f64]) {
    for value in values {
        out.extend_from_slice(&value.to_le_bytes());
    }
}

/// Read `<mode> <fields>` of a `b5 03 18` line as `[u, v, du, dv, t0, t1]`.
/// Mode `01` stores the chart, mode `05` `<u> <t0> <t1>` runs along V, and
/// mode `09` `<v> <t0> <t1>` runs along U.
fn referenced_line_chart(fields: &[u8]) -> Option<[f64; 6]> {
    let (&mode, lane) = fields.split_first()?;
    let lane = crate::wire::bytes::finite_f64_lane(lane)?
        .into_iter()
        .map(FiniteReal::get)
        .collect::<Vec<_>>();
    match (mode, &lane[..]) {
        (0x01, &[u, v, du, dv, t0, t1]) if du != 0.0 || dv != 0.0 => Some([u, v, du, dv, t0, t1]),
        (0x05, &[u, t0, t1]) => Some([u, 0.0, 0.0, 1.0, t0, t1]),
        (0x09, &[v, t0, t1]) => Some([0.0, v, 1.0, 0.0, t0, t1]),
        _ => None,
    }
}

/// Restate the payload of an edge-curve wrapper of `class` over the restated
/// `pcurves`.
///
/// A one-pcurve wrapper `81 pcurve <tail>` becomes the class-`24` surface
/// curve `81 pcurve 81 01 <t0> <t1> <0> 01`. Tail `0f <t0> <t1>` stores the
/// interval; another tail takes the pcurve's `interval`. A two-pcurve
/// wrapper `82 pcurve0 pcurve1 <sampled relation>` of class `23` or `25`
/// keeps its two support occurrences as the class-`25` `82 pcurve0 pcurve1`.
fn wrapper_payload(
    class: u8,
    pcurves: &[u32],
    tail: &[u8],
    interval: Option<[f64; 2]>,
) -> Option<(u8, Vec<u8>)> {
    match *pcurves {
        [pcurve] if class != 0x23 => {
            let interval = match tail {
                [0x0f, interval @ ..] if interval.len() == 16 => interval.to_vec(),
                _ => {
                    let [t0, t1] = interval?;
                    [t0.to_le_bytes(), t1.to_le_bytes()].concat()
                }
            };
            let mut out = vec![0x81];
            push_ref(&mut out, pcurve)?;
            out.extend_from_slice(&[0x81, 0x01]);
            out.extend_from_slice(&interval);
            out.extend_from_slice(&0.0f64.to_le_bytes());
            out.push(0x01);
            Some((0x24, out))
        }
        [first, second] => {
            let mut out = vec![0x82];
            push_ref(&mut out, first)?;
            push_ref(&mut out, second)?;
            Some((0x25, out))
        }
        _ => None,
    }
}

/// A clamped UV B-spline of a consolidated class-`21` record.
#[derive(Debug, PartialEq)]
struct Class21Spline {
    degree: u32,
    knots: Vec<FiniteReal>,
    multiplicities: Vec<u32>,
    poles: Vec<FiniteVector<2>>,
    /// Payload offset of the first pole.
    poles_at: usize,
}

/// Reads `<alloc_ref> 01 <degree> <knot_count> 04 <knots> <mult_tag>
/// [<multiplicities>] <poles> <suffix:36>`. Tag `01` gives interior
/// multiplicity `degree - 2`; tag `00` stores each multiplicity. The suffix
/// is `05 ? <0.0> <span> <1.0> ...`.
fn class_21_spline(payload: &[u8]) -> Option<Class21Spline> {
    let mut at = 0;
    allocation_reference(payload, &mut at)?;
    (payload.get(at) == Some(&0x01)).then_some(())?;
    at += 1;
    let degree = compact_int(payload, &mut at)?;
    let knot_count = usize::try_from(compact_int(payload, &mut at)?).ok()?;
    ((1..=11).contains(&degree) && knot_count >= 2 && payload.get(at) == Some(&0x04))
        .then_some(())?;
    at += 1;
    let mut knots = Vec::new();
    for _ in 0..knot_count {
        knots.push(f64_le(payload, at)?);
        at = at.checked_add(8)?;
    }
    knots
        .windows(2)
        .all(|pair| pair[0] < pair[1])
        .then_some(())?;
    let end = degree + 1;
    let tag = *payload.get(at)?;
    at += 1;
    let multiplicities = match tag {
        0x01 => {
            let interior = if knot_count == 2 {
                end
            } else {
                degree.checked_sub(2)?
            };
            (interior >= 1).then_some(())?;
            let mut multiplicities = vec![interior; knots.len()];
            multiplicities[0] = end;
            multiplicities[knot_count - 1] = end;
            multiplicities
        }
        0x00 => {
            let mut multiplicities = Vec::new();
            for _ in 0..knot_count {
                multiplicities.push(compact_int(payload, &mut at)?);
            }
            let interior = &multiplicities[1..knot_count - 1];
            (multiplicities[0] == end
                && multiplicities[knot_count - 1] == end
                && interior.iter().all(|&m| (1..=degree).contains(&m)))
            .then_some(())?;
            multiplicities
        }
        _ => return None,
    };
    let pole_count = multiplicities
        .iter()
        .try_fold(0u32, |sum, &m| sum.checked_add(m))?
        .checked_sub(end)?;
    let pole_count = usize::try_from(pole_count).ok()?;
    let pole_bytes = pole_count.checked_mul(16)?;
    (payload.len().checked_sub(at)? == pole_bytes.checked_add(36)?).then_some(())?;
    let mut poles = Vec::with_capacity(pole_count);
    for pole in 0..pole_count {
        let [u, v] =
            crate::wire::bytes::read_f64_array::<2>(payload, at + pole * 16)?.map(FiniteReal::get);
        poles.push(FiniteVector::new([u, v])?);
    }
    let suffix = payload.get(at + pole_bytes..)?;
    (suffix[0] == 0x05
        && f64_le(suffix, 2)?.get() == 0.0
        && f64_le(suffix, 10)?.get() > 0.0
        && f64_le(suffix, 18)?.get() == 1.0)
        .then_some(())?;
    Some(Class21Spline {
        degree,
        knots,
        multiplicities,
        poles,
        poles_at: at,
    })
}

/// Restate a packed plane `08 <control:u16le> <components>` as the `b5 03 27`
/// payload. Control bits 0-2 omit origin X/Y/Z, bits 4-6 omit U X/Y/Z, and
/// bits 8-10 omit V X/Y/Z; an omitted component is zero. Bits 3 and 7 make
/// the first kept U and V component an implied `1`. Bits 11 and 12 omit the
/// two fixed unit scalars. The packed plane stores no limits; it is the
/// unbounded chart.
fn packed_plane(payload: &[u8]) -> Option<Vec<u8>> {
    let mut view = cadmpeg_core::decode::View::over_retained(payload);
    if view.u8()? != 0x08 {
        return None;
    }
    let control = view.u16_le()?;
    (control >> 11 == 0b11).then_some(())?;
    let origin = masked_components(&mut view, control, false)?;
    let u = masked_components(&mut view, control >> 4, control >> 3 & 1 == 1)?;
    let v = masked_components(&mut view, control >> 8, control >> 7 & 1 == 1)?;
    view.is_empty().then_some(())?;
    let mut out = vec![0x80];
    push_f64s(&mut out, &origin);
    push_f64s(&mut out, &u);
    push_f64s(&mut out, &v);
    push_f64s(
        &mut out,
        &[
            1.0,
            1.0,
            -UNBOUNDED_LIMIT,
            UNBOUNDED_LIMIT,
            -UNBOUNDED_LIMIT,
            UNBOUNDED_LIMIT,
        ],
    );
    Some(out)
}

/// Restate a packed cylinder as the `b5 03 28` payload. The packed form is
/// `<origin:3f64> <mask:u8> <reference_x, stored_v components> <radius>
/// <u_range:2f64> <v_range:2f64> <tail mask> [<chart_origin:f64>]`. Mask bits
/// 0-5 omit reference-X and stored-V components as zero. Tail mask `07`
/// implies the angular factor `1`, the fixed `1`, and chart origin `0`; tail
/// mask `03` stores the chart origin.
fn packed_cylinder(payload: &[u8]) -> Option<Vec<u8>> {
    let mut view = cadmpeg_core::decode::View::over_retained(payload);
    let origin = [view.f64_le()?, view.f64_le()?, view.f64_le()?];
    let mask = u16::from(view.u8()?);
    (mask >> 6 == 0).then_some(())?;
    let reference_x = masked_components(&mut view, mask, false)?;
    let stored_v = masked_components(&mut view, mask >> 3, false)?;
    let lane = [
        view.f64_le()?,
        view.f64_le()?,
        view.f64_le()?,
        view.f64_le()?,
        view.f64_le()?,
    ];
    let chart_origin = match view.u8()? {
        0x07 => 0.0,
        0x03 => view.f64_le()?,
        _ => return None,
    };
    view.is_empty().then_some(())?;
    let mut out = vec![0x80];
    push_f64s(&mut out, &origin);
    push_f64s(&mut out, &reference_x);
    push_f64s(&mut out, &stored_v);
    push_f64s(&mut out, &lane);
    push_f64s(&mut out, &[1.0, 1.0, chart_origin]);
    Some(out)
}

/// Stations `(<f64le> <compact>){count}` exhausting `tail`.
fn explicit_stations(tail: &[u8], count: usize) -> Option<Vec<(f64, Vec<u8>)>> {
    let mut at = 0;
    let mut stations = Vec::with_capacity(count);
    for _ in 0..count {
        let parameter = f64_le(tail, at)?.get();
        at += 8;
        let arc_start = at;
        compact_int(tail, &mut at)?;
        stations.push((parameter, tail.get(arc_start..at)?.to_vec()));
    }
    (at == tail.len()).then_some(stations)
}

/// Line chart `[u, v, du, dv, t0, t1]` of a consolidated line pcurve.
///
/// A control below `20` with low bits `01` stores the tuple `(U, V0, V1)` of
/// a constant-U line, and low bits `02` store `(V, U0, U1)`; bits `10`, `04`,
/// and `08` omit the first, second, and third field as zero. The line runs
/// from the first to the second limit. Control `08` stores
/// `(t0, u, v, du, dv)` over `[t0, -t0]`, and control `00` stores
/// `(t0, t1, u, v, du, dv)`. Controls `48` and `40` store `(t0, u, v)` and
/// `(t0, t1, u, v)` of a V-axis line, `88` and `80` those of a U-axis line;
/// see [`implied_axis`] for their direction.
fn line_chart(control: u8, lane: &[f64]) -> Option<[f64; 6]> {
    match control {
        0x08 => {
            let &[t0, u, v, du, dv] = lane else {
                return None;
            };
            Some([u, v, du, dv, t0, -t0])
        }
        0x00 => {
            let &[t0, t1, u, v, du, dv] = lane else {
                return None;
            };
            Some([u, v, du, dv, t0, t1])
        }
        0x48 | 0x88 => {
            let &[t0, u, v] = lane else {
                return None;
            };
            let [du, dv] = implied_axis(control);
            Some([u, v, du, dv, t0, -t0])
        }
        0x40 | 0x80 => {
            let &[t0, t1, u, v] = lane else {
                return None;
            };
            let [du, dv] = implied_axis(control);
            Some([u, v, du, dv, t0, t1])
        }
        _ if control < 0x20 && matches!(control & 0x03, 0x01 | 0x02) => {
            let mut fields = [0.0; 3];
            let mut values = lane.iter();
            for (field, bit) in fields.iter_mut().zip([0x10, 0x04, 0x08]) {
                if control & bit == 0 {
                    *field = *values.next()?;
                }
            }
            values.next().is_none().then_some(())?;
            let [constant, first, second] = fields;
            let sign = if second >= first { 1.0 } else { -1.0 };
            let (t0, t1) = (sign * first, sign * second);
            Some(if control & 0x03 == 0x01 {
                [constant, 0.0, 0.0, sign, t0, t1]
            } else {
                [0.0, constant, sign, 0.0, t0, t1]
            })
        }
        _ => None,
    }
}

/// Direction of an axis line whose record omits the direction sign.
///
/// The record states only the axis. The negative axis direction is the
/// initial reading; a vertex witness can reverse it (see
/// `Restatement::orient_implied_lines`).
fn implied_axis(control: u8) -> [f64; 2] {
    if control & 0x80 != 0 {
        [-1.0, 0.0]
    } else {
        [0.0, -1.0]
    }
}

/// Edge senses of one loop in member order.
#[derive(Debug, PartialEq, Eq)]
struct LoopSenses {
    /// Whether each member traverses its edge from end to start.
    reversed: Vec<bool>,
    /// Whether the stored sense bits chose between two closed assignments.
    stored: bool,
}

/// Edge traversal senses of one loop.
///
/// The loop's ordered edges and their vertex identities admit at most two
/// closed head-to-tail assignments. One assignment is taken directly. Two
/// assignments (a two-edge cycle) take the stored sense bit: bit `3k+2` of
/// the packed lane is set for a forward edge in an unreversed loop, and
/// sense bit `80` reverses the loop.
fn loop_edge_reversal(vertices: &[[usize; 2]], packed: &[u8], sense: u8) -> Option<LoopSenses> {
    let mut solutions = Vec::new();
    for first_reversed in [false, true] {
        let [start, end] = vertices.first()?.map(|vertex| vertex);
        let (initial, mut current) = if first_reversed {
            (end, start)
        } else {
            (start, end)
        };
        let mut senses = vec![first_reversed];
        let mut closed = true;
        for &[from, to] in &vertices[1..] {
            if from == current {
                senses.push(false);
                current = to;
            } else if to == current {
                senses.push(true);
                current = from;
            } else {
                closed = false;
                break;
            }
        }
        if closed && current == initial && !solutions.contains(&senses) {
            solutions.push(senses);
        }
    }
    match solutions.len() {
        1 => solutions.pop().map(|reversed| LoopSenses {
            reversed,
            stored: false,
        }),
        2 => {
            let loop_reversed = sense & 0x80 != 0;
            let stored = (0..vertices.len())
                .map(|edge| {
                    let bit = 3 * edge + 2;
                    let forward = packed
                        .get(bit / 8)
                        .is_some_and(|byte| byte >> (bit % 8) & 1 == 1);
                    forward == loop_reversed
                })
                .collect::<Vec<_>>();
            solutions
                .into_iter()
                .find(|senses| *senses == stored)
                .map(|reversed| LoopSenses {
                    reversed,
                    stored: true,
                })
        }
        _ => None,
    }
}

mod orientation;

#[cfg(test)]
mod tests;
