// SPDX-License-Identifier: Apache-2.0
//! Product structure of a product document: the root product, its
//! instances, their placements, and the documents the instances place
//! ([spec §7.7](https://github.com/cadmpeg/cadmpeg/blob/main/docs/formats/catia.md#77-product-structure)).

use std::collections::{BTreeMap, BTreeSet, HashMap};

use cadmpeg_core::decode::{CompanionLoad, DecodeContext, View};
use cadmpeg_core::CodecError;
use cadmpeg_ir::document::{CadIr, EntityRewrite, Model, SourceMeta, Topology};
use cadmpeg_ir::hash::digest::Sha256Digest;
use cadmpeg_ir::ids::{IdentityKey, IdentityNamespace, OccurrenceId, ProductDefinitionId};
use cadmpeg_ir::products::{
    ExternalDocument, Occurrence, ProductDefinition, ProductDefinitionKind, Storage,
};
use cadmpeg_ir::report::loss::LossNote;
use cadmpeg_ir::transform::Transform;

use crate::loss::CatiaLossCode;
use crate::native::entity_record::{CatiaEntityRecord, CatiaEntityRecordBody};
use crate::native::feature_tree::{
    field_token, int_token, object_payload, payload_field, segment, token_entry, SegmentValue,
};
use crate::native::paired_records::PairedRecords;
use crate::native::{CatiaCatalog, CatiaNative, CatiaObjectRecord};

const PRODUCT_CLASS: &str = "ASMPRODUCT";
const COMPONENTS: &str = "_Component";
const REPRESENTATION_BAGS: &str = "_BagRepsList";
const INSTANCE_NAME: &str = "_InstanceName";
const PART_NUMBER: &str = "_PartNumber";
const POSITION: &str = "_Position";

/// Type bytes of a placement value packet.
const POSITION_TYPE: [u8; 2] = [0xf4, 0x07];
/// Type bytes of the two string value packets.
const STRING_TYPES: [[u8; 2]; 2] = [[0xc0, 0x12], [0xc1, 0x12]];
/// A placement body: the count atom thirteen, the list marker, twelve slots.
const POSITION_HEAD: [u8; 2] = [0x8d, 0x81];
const POSITION_SLOTS: usize = 12;

/// Byte length of a document link.
const LINK_LEN: usize = 29;
const LINK_LEAD: [u8; 2] = [0x11, 0x03];
const LINK_ENTITY_LEAD: [u8; 7] = [0x07, 0x00, 0x00, 0x00, 0x05, 0x00, 0x09];
/// Marker before the sixteen-byte identifier of a container declaration.
const DECLARATION_IDENTIFIER_LEAD: [u8; 8] = [0x03, 0x00, 0xf7, 0x00, 0x03, 0x00, 0x00, 0x00];
const PRODUCT_CONTAINER_NAME: &[u8] = b"CATProdCont\0";
/// Bytes from a declaration's class name to its identifier marker: two
/// class names and their padding.
const DECLARATION_NAME_SPAN: usize = 256;
/// Bytes read first from the start of a sibling's `Data` stream.
const FIRST_DECLARATIONS_PEEK: u32 = 1 << 11;
/// Bytes read from the start of a sibling's `Data` stream when the first
/// read holds no product container declaration.
const DECLARATION_PEEK: u32 = 1 << 16;
/// Largest directory read from a sibling document.
// resource-cap: MAX_SIBLING_DIRECTORY = 2
const MAX_SIBLING_DIRECTORY: u32 = 4 << 20;
/// Deepest chain of product documents that open one another.
// resource-cap: MAX_DOCUMENT_DEPTH = 2
const MAX_DOCUMENT_DEPTH: usize = 32;
const DOCUMENT_EXTENSIONS: [&str; 2] = ["CATPart", "CATProduct"];
const PRODUCT_EXTENSION: &str = "CATProduct";
const PART_EXTENSION: &str = "CATPart";
/// The identity a document decode gives its own root definition.
const ROOT_DEFINITION: &str = "catia:model:product-definition#root";

/// Sixteen-byte identifier of a container declaration.
#[derive(Debug, Clone, Copy, PartialEq, Eq, PartialOrd, Ord, Hash)]
pub(crate) struct ContainerId(pub(crate) [u8; 16]);

impl std::fmt::Display for ContainerId {
    fn fmt(&self, out: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        self.0.iter().try_for_each(|byte| write!(out, "{byte:02x}"))
    }
}

/// The object that a document link names: an entity of the product
/// container of another document.
#[derive(Debug, Clone, Copy, PartialEq, Eq, PartialOrd, Ord, Hash)]
pub(crate) struct DocumentLink {
    pub(crate) container: ContainerId,
    pub(crate) entity: u32,
}

/// The stored placement of an instance in its owner's frame.
#[derive(Debug, Clone, Copy, PartialEq)]
pub(crate) enum Placement {
    /// No placement value is stored.
    Unstated,
    /// Twelve finite slots: the X, Y, and Z axis vectors, then the origin.
    Slots([f64; POSITION_SLOTS]),
    /// A placement value is stored and is not twelve finite slots.
    Unread,
}

/// What an instance places.
#[derive(Debug, Clone, PartialEq)]
pub(crate) enum Prototype {
    /// The root product of another document.
    Document(DocumentLink),
    /// A component stored in this document, with its own instances.
    Component(Vec<Instance>),
}

/// One instance of a product.
#[derive(Debug, Clone, PartialEq)]
pub(crate) struct Instance {
    pub(crate) entity_id: u32,
    pub(crate) entity_record: String,
    pub(crate) name: Option<String>,
    pub(crate) placement: Placement,
    pub(crate) prototype: Prototype,
}

/// The product structure one object graph stores.
#[derive(Debug, Clone, PartialEq)]
pub(crate) struct ProductStructure {
    pub(crate) graph_offset: u64,
    pub(crate) root_entity: u32,
    pub(crate) part_number: Option<String>,
    pub(crate) instances: Vec<Instance>,
    /// Listed components that are not product records.
    pub(crate) unread_components: usize,
}

/// The identifier of the `CATProdCont` declaration at the start of an outer
/// `Data` stream.
fn declaration_id(stream: &[u8]) -> Option<ContainerId> {
    let name = memchr::memmem::find(stream, PRODUCT_CONTAINER_NAME)?;
    let span = stream.get(name..)?;
    let span = span.get(..span.len().min(DECLARATION_NAME_SPAN))?;
    let marker = memchr::memmem::find(span, &DECLARATION_IDENTIFIER_LEAD)?;
    let start = name + marker + DECLARATION_IDENTIFIER_LEAD.len();
    Some(ContainerId(stream.get(start..start + 16)?.try_into().ok()?))
}

/// The identifier of the `CATProdCont` declaration in the outer `Data`
/// stream of `file`: the identity that a document link of another document
/// stores for this one.
pub(crate) fn product_container_id(file: &[u8]) -> Option<ContainerId> {
    declaration_id(&crate::container::outer_data_stream(file)?)
}

/// The product container identifier of the sibling document `name`, read
/// from its header, its directory, and the start of its `Data` stream.
fn sibling_container_id(
    ctx: &DecodeContext<'_>,
    name: &str,
) -> Result<Option<ContainerId>, CodecError> {
    let Some(header) = ctx.read_companion_at(None, name, 0, 16)? else {
        return Ok(None);
    };
    let Some((offset, length)) = header
        .strip_prefix(crate::container::OUTER_MAGIC.as_slice())
        .and_then(|words| View::u32_be_at(words, 0).zip(View::u32_be_at(words, 4)))
        .filter(|(_, length)| *length <= MAX_SIBLING_DIRECTORY)
    else {
        return Ok(None);
    };
    let Some(directory) =
        ctx.read_companion_at(None, name, u64::from(offset), u64::from(length))?
    else {
        return Ok(None);
    };
    let Some((data_offset, data_length)) = usize::try_from(offset)
        .ok()
        .zip(usize::try_from(length).ok())
        .and_then(|(offset, length)| offset.checked_add(length))
        .and_then(|file_len| crate::container::outer_data_extent(&directory, file_len))
    else {
        return Ok(None);
    };
    for peek in [FIRST_DECLARATIONS_PEEK, DECLARATION_PEEK] {
        let length = data_length.min(peek);
        let id = ctx
            .read_companion_at(None, name, u64::from(data_offset), u64::from(length))?
            .and_then(|stream| declaration_id(&stream));
        if id.is_some() || length == data_length {
            return Ok(id);
        }
    }
    Ok(None)
}

/// The sibling documents of the decoded input, by product container
/// identifier, in name order.
#[derive(Default)]
struct Siblings(BTreeMap<ContainerId, Vec<String>>);

impl Siblings {
    fn index(ctx: &DecodeContext<'_>) -> Result<Self, CodecError> {
        let mut siblings = Self::default();
        for name in ctx.companion_siblings(None).unwrap_or_default() {
            let is_document = name.rsplit_once('.').is_some_and(|(_, extension)| {
                DOCUMENT_EXTENSIONS
                    .iter()
                    .any(|document| extension.eq_ignore_ascii_case(document))
            });
            if !is_document {
                continue;
            }
            if let Some(id) = sibling_container_id(ctx, &name)? {
                siblings.0.entry(id).or_default().push(name);
            }
        }
        Ok(siblings)
    }
}

/// One `<field> <prefix> <E8|E9> <type> 37 <body> FE` packet of a product
/// record's value payload.
struct ValuePacket<'p> {
    name: &'p str,
    kind: [u8; 2],
    body: &'p [u8],
}

/// Byte length of the body token at `at`.
fn body_token_len(body: &[u8], at: usize) -> Option<usize> {
    Some(match *body.get(at)? {
        0x32 | 0x80 => 5,
        0xe6 => 9,
        0xe5 => 5usize.checked_add(usize::try_from(View::u32_le_at(body, at + 1)?).ok()?)?,
        0xd1..=0xe4 => 2,
        _ => 1,
    })
}

/// The packets of `payload` up to the first byte that no packet covers.
fn value_packets<'p>(payload: &'p [u8], catalog: &'p CatiaCatalog) -> Vec<ValuePacket<'p>> {
    let mut packets = Vec::new();
    let mut at = 0;
    while payload.get(at..).is_some_and(|rest| {
        !rest.is_empty() && rest.iter().any(|byte| *byte != 0xfe)
    }) {
        let packet = (|| {
            let (_, entry, next) = payload_field(payload, at, catalog)?;
            let (_, next) = int_token(payload, next)?;
            let opcode = *payload.get(next)?;
            let kind: [u8; 2] = payload.get(next + 1..next + 3)?.try_into().ok()?;
            let separator = match opcode {
                0xe8 => next + 3,
                0xe9 => (payload.get(next + 3) == Some(&0x20)).then_some(next + 4)?,
                _ => return None,
            };
            (payload.get(separator) == Some(&0x37)).then_some(())?;
            let start = separator + 1;
            let mut end = start;
            while *payload.get(end)? != 0xfe {
                end = end.checked_add(body_token_len(payload, end)?)?;
            }
            let body = payload.get(start..end)?;
            let after = if body.is_empty() && payload.get(end + 1) == Some(&0xfe) {
                end + 2
            } else {
                end + 1
            };
            Some((
                ValuePacket {
                    name: entry.value.as_str(),
                    kind,
                    body,
                },
                after,
            ))
        })();
        let Some((packet, after)) = packet else {
            break;
        };
        packets.push(packet);
        at = after;
    }
    packets
}

fn string_value<'p>(
    packets: &[ValuePacket<'p>],
    name: &str,
    catalog: &'p CatiaCatalog,
) -> Option<&'p str> {
    let packet = packets
        .iter()
        .find(|packet| packet.name == name && STRING_TYPES.contains(&packet.kind))?;
    let (token, rest) = field_token(packet.body)?;
    rest.is_empty()
        .then(|| token_entry(catalog, token))
        .flatten()
        .map(|entry| entry.value.as_str())
}

fn placement(packets: &[ValuePacket<'_>]) -> Placement {
    let Some(packet) = packets
        .iter()
        .find(|packet| packet.name == POSITION && packet.kind == POSITION_TYPE)
    else {
        return Placement::Unstated;
    };
    let slots = (|| {
        let mut rest = packet.body.strip_prefix(&POSITION_HEAD)?;
        let mut slots = [0.0; POSITION_SLOTS];
        for slot in &mut slots {
            (*slot, rest) = match rest {
                [0xe7, rest @ ..] => (1.0, rest),
                [0xe8, rest @ ..] => (0.0, rest),
                [0xe6, rest @ ..] => (View::f64_le_at(rest, 0)?, rest.get(8..)?),
                _ => return None,
            };
        }
        (rest.is_empty() && slots.iter().all(|slot| slot.is_finite())).then_some(slots)
    })();
    slots.map_or(Placement::Unread, Placement::Slots)
}

/// The class a definition prefix `<lead> <flags> <class> <second>` names.
fn class_name<'c>(entity: &CatiaEntityRecord, catalog: &'c CatiaCatalog) -> Option<&'c str> {
    let CatiaEntityRecordBody::Nested {
        definition_prefix, ..
    } = &entity.body
    else {
        return None;
    };
    let (token, _) = field_token(definition_prefix.get(2..)?)?;
    token_entry(catalog, token).map(|entry| entry.value.as_str())
}

fn value_payload(entity: &CatiaEntityRecord) -> &[u8] {
    match &entity.body {
        CatiaEntityRecordBody::Nested { value_payload, .. } => value_payload,
        CatiaEntityRecordBody::Inline(_) => &[],
    }
}

/// The document link in an object record head
/// `<lead> 00 E5 <29:u32le> 11 03 <container[16]> 07 00 00 00 05 00 09 <entity:u32le> ...`.
fn document_link(file: &[u8], object: &CatiaObjectRecord) -> Option<DocumentLink> {
    let start = usize::try_from(object.byte_offset).ok()?;
    let end = start.checked_add(usize::try_from(object.byte_len).ok()?)?;
    let head_end = end.checked_sub(object.payload.size)?.checked_sub(6)?;
    let head = file.get(start.checked_add(6)?..head_end)?;
    let blob = head.get(1..)?.strip_prefix(&[0x00, 0xe5])?;
    (usize::try_from(View::u32_le_at(blob, 0)?).ok()? == LINK_LEN).then_some(())?;
    let link = blob.get(4..4 + LINK_LEN)?;
    let link = link.strip_prefix(&LINK_LEAD)?;
    let (container, rest) = link.split_first_chunk::<16>()?;
    let entity = rest.strip_prefix(&LINK_ENTITY_LEAD)?;
    Some(DocumentLink {
        container: ContainerId(*container),
        entity: (entity.len() == 4)
            .then(|| View::u32_le_at(entity, 0))
            .flatten()?,
    })
}

struct Graph<'n> {
    file: &'n [u8],
    id: &'n str,
    catalog: &'n CatiaCatalog,
    pairs: &'n PairedRecords<'n, 'n>,
}

impl<'n> Graph<'n> {
    /// The entities that the object record of `object` lists under `field`.
    fn members(&self, object: &CatiaObjectRecord, field: &str) -> Vec<u32> {
        let Some(payload) = object_payload(self.file, object) else {
            return Vec::new();
        };
        segment(payload, self.catalog)
            .segments
            .iter()
            .filter(|segment| segment.entry.value == field)
            .flat_map(|segment| match &segment.value {
                SegmentValue::List(items) => items.iter().map(|item| item.entity_id).collect(),
                SegmentValue::Single { .. } | SegmentValue::FieldOf { .. } => Vec::new(),
            })
            .collect()
    }

    fn product(&self, entity_id: u32) -> Option<(&'n CatiaEntityRecord, &'n CatiaObjectRecord)> {
        self.pairs
            .pair(self.id, entity_id)
            .filter(|(entity, _)| class_name(entity, self.catalog) == Some(PRODUCT_CLASS))
    }

    /// The instances that `owner` lists, and the count of listed components
    /// that are not product records. `path` holds the components whose
    /// instances are being read.
    fn instances(
        &self,
        owner: &CatiaObjectRecord,
        path: &mut BTreeSet<u32>,
    ) -> (Vec<Instance>, usize) {
        let mut instances = Vec::new();
        let mut unread = 0;
        for entity_id in self.members(owner, COMPONENTS) {
            let Some((entity, object)) = self.product(entity_id).filter(|_| path.insert(entity_id))
            else {
                unread += 1;
                continue;
            };
            let packets = value_packets(value_payload(entity), self.catalog);
            let placement = self
                .members(object, REPRESENTATION_BAGS)
                .into_iter()
                .filter_map(|bag| self.pairs.pair(self.id, bag))
                .map(|(bag, _)| placement(&value_packets(value_payload(bag), self.catalog)))
                .find(|placement| *placement != Placement::Unstated)
                .unwrap_or(Placement::Unstated);
            let prototype = match document_link(self.file, object) {
                Some(link) => Prototype::Document(link),
                None => {
                    let (nested, nested_unread) = self.instances(object, path);
                    unread += nested_unread;
                    Prototype::Component(nested)
                }
            };
            path.remove(&entity_id);
            instances.push(Instance {
                entity_id,
                entity_record: entity.id.clone(),
                name: string_value(&packets, INSTANCE_NAME, self.catalog).map(str::to_owned),
                placement,
                prototype,
            });
        }
        (instances, unread)
    }
}

/// The product structures of `native`, one for each object graph that
/// states a single root product. The second value counts the graphs that
/// hold product records and state no single root.
pub(crate) fn read(file: &[u8], native: &CatiaNative) -> (Vec<ProductStructure>, usize) {
    let catalogs = native
        .catalogs
        .iter()
        .map(|catalog| (catalog.id.as_str(), catalog))
        .collect::<HashMap<_, _>>();
    let objects = native
        .object_graphs
        .iter()
        .flat_map(|graph| &graph.records)
        .collect::<Vec<_>>();
    let pairs = PairedRecords::new(&native.entity_records, &objects);
    let mut structures = Vec::new();
    let mut unresolved = 0;
    for graph in &native.object_graphs {
        let Some(catalog) = graph
            .catalog
            .as_deref()
            .and_then(|id| catalogs.get(id).copied())
        else {
            continue;
        };
        let reader = Graph {
            file,
            id: graph.id.as_str(),
            catalog,
            pairs: &pairs,
        };
        let local = graph
            .records
            .iter()
            .filter_map(|record| reader.product(record.entity_id()?))
            .filter(|(_, object)| document_link(file, object).is_none())
            .collect::<Vec<_>>();
        if local.is_empty() {
            continue;
        }
        let listed = local
            .iter()
            .flat_map(|(_, object)| reader.members(object, COMPONENTS))
            .collect::<BTreeSet<_>>();
        let mut roots = local
            .iter()
            .filter(|(entity, _)| !listed.contains(&entity.entity_id));
        let (Some((root, root_object)), None) = (roots.next(), roots.next()) else {
            unresolved += 1;
            continue;
        };
        let mut path = BTreeSet::from([root.entity_id]);
        let (instances, unread_components) = reader.instances(root_object, &mut path);
        let packets = value_packets(value_payload(root), catalog);
        structures.push(ProductStructure {
            graph_offset: graph.byte_offset,
            root_entity: root.entity_id,
            part_number: string_value(&packets, PART_NUMBER, catalog).map(str::to_owned),
            instances,
            unread_components,
        });
    }
    (structures, unresolved)
}

/// The placement as an affine transform: slots zero to eight are the images
/// of the X, Y, and Z axes, and slots nine to eleven are the origin.
fn transform(slots: &[f64; POSITION_SLOTS]) -> Option<Transform> {
    Transform::affine(std::array::from_fn(|row| {
        [slots[row], slots[3 + row], slots[6 + row], slots[9 + row]]
    }))
}

/// Whether the reading of the nine axis slots as columns or as rows gives
/// different placements.
fn axis_order_matters(slots: &[f64; POSITION_SLOTS]) -> bool {
    [(1, 3), (2, 6), (5, 7)]
        .into_iter()
        .any(|(upper, lower)| slots[upper].to_bits() != slots[lower].to_bits())
}

fn identity_key(key: std::fmt::Arguments<'_>) -> Result<IdentityKey, CodecError> {
    IdentityKey::try_from(key.to_string()).map_err(CodecError::malformed)
}

/// The file whose records are being stated: the root file, or a component
/// file by the key of its `File` definition.
#[derive(Clone, Copy)]
struct Scope<'k>(Option<&'k str>);

impl Scope<'_> {
    fn identities(self, kind: &str) -> Result<IdentityNamespace, CodecError> {
        let scope = match self.0 {
            Some(key) => format!("{key}@model"),
            None => "model".to_owned(),
        };
        IdentityNamespace::new("catia", scope, kind).map_err(CodecError::malformed)
    }

    fn definition(self, key: std::fmt::Arguments<'_>) -> Result<ProductDefinitionId, CodecError> {
        Ok(ProductDefinitionId::compose(
            &self.identities("product-definition")?,
            identity_key(key)?,
        ))
    }
}

/// A product document read from a sibling file.
struct OpenedDocument {
    digest: Sha256Digest,
    source: SourceMeta,
    structure: ProductStructure,
}

/// A part document decoded from a sibling file, before its records take the
/// scope of the component file that places it.
#[derive(Clone)]
struct DecodedPart {
    digest: Sha256Digest,
    source: SourceMeta,
    geometry: Topology,
    model: Model,
    losses: usize,
}

/// Rewrites the identities of a part document read as the component file
/// `key`: its root definition becomes the `File` definition `file`, and
/// every other record takes the scope qualifier `<key>@`.
struct ComponentScope<'c, 'a, 'k> {
    ctx: &'c DecodeContext<'a>,
    key: &'k str,
    file: &'k str,
}

impl EntityRewrite for ComponentScope<'_, '_, '_> {
    type Error = CodecError;

    fn rewrite<T: cadmpeg_ir::schema::rewrite::typed::RewriteIdentities>(
        &mut self,
        entity: T,
    ) -> Result<T, Self::Error> {
        cadmpeg_ir::schema::rewrite::identities(self.ctx, entity, |id: &str| {
            if id == ROOT_DEFINITION {
                return Ok(self.file.to_owned());
            }
            Ok(match id.strip_prefix("catia:") {
                Some(rest) if !rest.split(':').next().is_some_and(|scope| scope.contains('@')) => {
                    format!("catia:{}@{rest}", self.key)
                }
                _ => id.to_owned(),
            })
        })
    }
}

struct Transfer<'c, 'a, 'r> {
    ctx: &'c DecodeContext<'a>,
    siblings: Siblings,
    refusal: &'r mut crate::nurbs::LaneRefusals,
    geometry: Topology,
    model: Model,
    /// The part documents decoded so far, by sibling name.
    parts: BTreeMap<String, Option<DecodedPart>>,
    merged_parts: usize,
    merged_part_losses: usize,
    definitions: Vec<ProductDefinition>,
    occurrences: Vec<Occurrence>,
    digests: Vec<(ProductDefinitionId, Sha256Digest)>,
    /// The definition stated for a link, by the key of the placing file.
    documents: BTreeMap<(Option<String>, DocumentLink), ProductDefinitionId>,
    /// The product documents whose instances are being read.
    open: Vec<ContainerId>,
    component_files: usize,
    notes: Vec<LossNote>,
    unopened: BTreeSet<ContainerId>,
    unopened_occurrences: usize,
    assumed_paths: usize,
    unread_placements: usize,
    assumed_axis_orders: usize,
}

impl Transfer<'_, '_, '_> {
    /// Reads the product structure of the sibling `name`, when it is a
    /// product document that states one.
    fn open(&mut self, name: &str) -> Result<Option<OpenedDocument>, CodecError> {
        let CompanionLoad::Loaded { view, .. } = self.ctx.open_companion(None, name)? else {
            return Ok(None);
        };
        let file = view.window();
        let Ok(scan) = crate::container::scan_bytes(self.ctx, file) else {
            return Ok(None);
        };
        let matched = crate::dialect::classify(&scan)?;
        let native = CatiaNative::decode_with_record_sources(
            self.ctx,
            file,
            &crate::container::consolidated_record_sources(&scan),
            self.refusal,
        )?;
        self.notes.extend(self.refusal.take_notes());
        let (mut structures, _) = read(file, &native);
        structures.retain(|structure| !structure.instances.is_empty());
        let (Some(structure), true) = (structures.pop(), structures.is_empty()) else {
            return Ok(None);
        };
        Ok(Some(OpenedDocument {
            digest: Sha256Digest::digest(file),
            source: crate::assemble::source_meta(&scan, &matched)?,
            structure,
        }))
    }

    /// Decodes the sibling part document `name`, once for the transfer.
    fn part(&mut self, name: &str) -> Result<Option<DecodedPart>, CodecError> {
        if let Some(part) = self.parts.get(name) {
            return Ok(part.clone());
        }
        let part = match self.ctx.open_companion(None, name)? {
            CompanionLoad::Loaded { view, .. } => {
                let digest = Sha256Digest::digest(view.window());
                match crate::decode::decode(self.ctx, view) {
                    Ok(mut decoded) => {
                        // The native records are not merged, so a binding
                        // that only names one has no referent.
                        decoded
                            .ir
                            .model
                            .appearance_bindings
                            .retain(|binding| binding.native_ref.is_none());
                        decoded.ir.source.map(|source| DecodedPart {
                            digest,
                            source,
                            geometry: decoded.ir.geometry,
                            model: decoded.ir.model,
                            losses: decoded.body.losses.len(),
                        })
                    }
                    Err(error @ CodecError::ResourceLimit(_)) => return Err(error),
                    Err(_) => None,
                }
            }
            CompanionLoad::Unavailable(_) => None,
        };
        self.parts.insert(name.to_owned(), part.clone());
        Ok(part)
    }

    /// States the sibling part document `name` as the component file `id`
    /// with the key `key`: its geometry and model records, rescoped, and its
    /// root definition as the `File` definition.
    fn merge_part(
        &mut self,
        part: DecodedPart,
        id: &ProductDefinitionId,
        key: &str,
        document: ExternalDocument,
    ) -> Result<(), CodecError> {
        let mut scope = ComponentScope {
            ctx: self.ctx,
            key,
            file: id.as_str(),
        };
        self.geometry
            .extend_rewritten(part.geometry, &mut scope)
            .map_err(CodecError::from)?;
        self.model
            .extend_rewritten(part.model, &mut scope)
            .map_err(CodecError::from)?;
        let storage = Storage::File {
            document,
            source: Some(part.source),
        };
        match self
            .model
            .product_definitions
            .iter_mut()
            .find(|definition| definition.id == *id)
        {
            Some(definition) => {
                definition.storage = storage;
                definition.kind = Some(ProductDefinitionKind::Part);
            }
            None => {
                let mut definition = ProductDefinition::new(id.clone(), storage);
                definition.kind = Some(ProductDefinitionKind::Part);
                self.model.product_definitions.push(definition);
            }
        }
        self.digests.push((id.clone(), part.digest));
        self.merged_parts += 1;
        self.merged_part_losses += part.losses;
        Ok(())
    }

    /// The definition that `link` places from the file `scope`: a component
    /// file where a sibling product document holds the container, and else
    /// a document that is not opened.
    fn document(
        &mut self,
        scope: Scope<'_>,
        link: DocumentLink,
    ) -> Result<ProductDefinitionId, CodecError> {
        let memo = (scope.0.map(str::to_owned), link);
        if let Some(id) = self.documents.get(&memo) {
            return Ok(id.clone());
        }
        let names = self.siblings.0.get(&link.container);
        self.assumed_paths += usize::from(names.is_some_and(|names| names.len() > 1));
        let path = names.and_then(|names| names.first()).cloned();
        let document = {
            let document = ExternalDocument::document_id(link.container.to_string())
                .with_object(link.entity.to_string());
            ExternalDocument {
                path: path
                    .as_deref()
                    .and_then(cadmpeg_core::text::NonBlankString::new),
                ..document
            }
        };
        let opened = match path.as_deref().filter(|name| {
            name.rsplit_once('.')
                .is_some_and(|(_, extension)| extension.eq_ignore_ascii_case(PRODUCT_EXTENSION))
                && !self.open.contains(&link.container)
                && self.open.len() < MAX_DOCUMENT_DEPTH
        }) {
            Some(name) => self.open(name)?,
            None => None,
        };
        let part = match path.as_deref().filter(|name| {
            opened.is_none()
                && name
                    .rsplit_once('.')
                    .is_some_and(|(_, extension)| extension.eq_ignore_ascii_case(PART_EXTENSION))
        }) {
            Some(name) => self.part(name)?,
            None => None,
        };
        if let Some(part) = part {
            self.component_files += 1;
            let key = format!("file-{}", self.component_files);
            let id = scope.definition(format_args!("{key}"))?;
            self.merge_part(part, &id, &key, document)?;
            self.documents.insert(memo, id.clone());
            return Ok(id);
        }
        self.ctx
            .charge_entities(1, "admit CATIA placed document definition")?;
        let id = match opened {
            Some(opened) if opened.structure.root_entity == link.entity => {
                self.component_files += 1;
                let key = format!("file-{}", self.component_files);
                let id = scope.definition(format_args!("{key}"))?;
                let mut definition = ProductDefinition::new(
                    id.clone(),
                    Storage::File {
                        document,
                        source: Some(opened.source),
                    },
                );
                definition.kind = Some(ProductDefinitionKind::Assembly);
                definition.part_number = opened.structure.part_number;
                self.open.push(link.container);
                definition.occurrences = self.occurrences(
                    Scope(Some(&key)),
                    opened.structure.graph_offset,
                    &opened.structure.instances,
                )?;
                self.open.pop();
                self.digests.push((id.clone(), opened.digest));
                self.definitions.push(definition);
                id
            }
            _ => {
                self.unopened.insert(link.container);
                let id = scope.definition(format_args!(
                    "document-{}-{}",
                    link.container, link.entity
                ))?;
                self.definitions
                    .push(ProductDefinition::new(id.clone(), Storage::External(document)));
                id
            }
        };
        self.documents.insert(memo, id.clone());
        Ok(id)
    }

    /// States the occurrences of `instances` and returns their identities.
    fn occurrences(
        &mut self,
        scope: Scope<'_>,
        graph_offset: u64,
        instances: &[Instance],
    ) -> Result<Vec<OccurrenceId>, CodecError> {
        let mut owned = Vec::with_capacity(instances.len());
        for instance in instances {
            let prototype = match &instance.prototype {
                Prototype::Document(link) => {
                    let id = self.document(scope, *link)?;
                    self.unopened_occurrences += usize::from(self.unopened.contains(&link.container));
                    id
                }
                Prototype::Component(nested) => {
                    let id = scope.definition(format_args!(
                        "component-{graph_offset}-{}",
                        instance.entity_id
                    ))?;
                    self.ctx
                        .charge_entities(1, "admit CATIA component definition")?;
                    let mut definition = ProductDefinition::new(id.clone(), Storage::Embedded);
                    definition.kind = Some(ProductDefinitionKind::Assembly);
                    definition.native_ref = scope.0.is_none().then(|| instance.entity_record.clone());
                    definition.occurrences = self.occurrences(scope, graph_offset, nested)?;
                    self.definitions.push(definition);
                    id
                }
            };
            let placement = match &instance.placement {
                Placement::Unstated => None,
                Placement::Unread => {
                    self.unread_placements += 1;
                    None
                }
                Placement::Slots(slots) => {
                    self.assumed_axis_orders += usize::from(axis_order_matters(slots));
                    transform(slots)
                }
            };
            let id = OccurrenceId::compose(
                &scope.identities("occurrence")?,
                identity_key(format_args!(
                    "instance-{graph_offset}-{}",
                    instance.entity_id
                ))?,
            );
            self.ctx
                .charge_entities(1, "admit CATIA product occurrence")?;
            let mut occurrence = Occurrence::new(id.clone(), prototype, placement);
            occurrence.name.clone_from(&instance.name);
            occurrence.native_ref = scope.0.is_none().then(|| instance.entity_record.clone());
            self.occurrences.push(occurrence);
            owned.push(id);
        }
        Ok(owned)
    }
}

/// The component files a product transfer read, by `File` definition.
pub(crate) type ComponentDigests = Vec<(ProductDefinitionId, Sha256Digest)>;

/// What a product transfer stated beyond the model records.
#[derive(Debug, PartialEq)]
pub(crate) struct ProductTransfer {
    pub(crate) component_files: ComponentDigests,
    /// Whether a component part file gave the document a body.
    pub(crate) geometry_merged: bool,
}

/// States the product structure of the document in `ir`: the root
/// definition with its part number, one occurrence for each instance, and
/// one definition for each placed document or component. A sibling product
/// document that holds a placed container is read as a component file.
/// Returns the digests of the component files, or `None` where the document
/// states no instance.
pub(crate) fn transfer(
    ctx: &DecodeContext<'_>,
    ir: &mut CadIr,
    file: &[u8],
    native: &CatiaNative,
    refusal: &mut crate::nurbs::LaneRefusals,
    losses: &mut Vec<LossNote>,
) -> Result<Option<ProductTransfer>, CodecError> {
    let (structures, unresolved_roots) = read(file, native);
    let unread_components = structures
        .iter()
        .map(|structure| structure.unread_components)
        .sum::<usize>();
    if unresolved_roots != 0 || unread_components != 0 {
        losses.push(CatiaLossCode::AssemblyStructureUnresolved.note(format!(
            "{unresolved_roots} product graph(s) state no single root product and \
             {unread_components} listed component(s) are not product records; their instances \
             do not transfer"
        )));
    }
    let mut assemblies = structures
        .iter()
        .filter(|structure| !structure.instances.is_empty());
    let (Some(structure), None) = (assemblies.next(), assemblies.next()) else {
        return Ok(None);
    };
    let own = product_container_id(file);
    let mut state = Transfer {
        ctx,
        siblings: Siblings::index(ctx)?,
        refusal,
        geometry: Topology::default(),
        model: Model::default(),
        parts: BTreeMap::new(),
        merged_parts: 0,
        merged_part_losses: 0,
        definitions: Vec::new(),
        occurrences: Vec::new(),
        digests: Vec::new(),
        documents: BTreeMap::new(),
        open: own.into_iter().collect(),
        component_files: 0,
        notes: Vec::new(),
        unopened: BTreeSet::new(),
        unopened_occurrences: 0,
        assumed_paths: 0,
        unread_placements: 0,
        assumed_axis_orders: 0,
    };
    let owned = state.occurrences(Scope(None), structure.graph_offset, &structure.instances)?;
    let document = own.map_or_else(ExternalDocument::default, |id| {
        ExternalDocument::document_id(id.to_string()).with_object(structure.root_entity.to_string())
    });
    let root = ir
        .state_root_definition(ctx, Scope(None).definition(format_args!("root"))?, document)?
        .ok_or_else(|| CodecError::malformed("CATIA product decode states no root definition"))?;
    root.kind = Some(ProductDefinitionKind::Assembly);
    root.part_number.clone_from(&structure.part_number);
    root.occurrences.extend(owned);
    ir.model.product_definitions.extend(state.definitions);
    ir.model.occurrences.extend(state.occurrences);
    let geometry_merged = !state.geometry.bodies.is_empty();
    let mut unchanged = Unchanged;
    ir.geometry
        .extend_rewritten(state.geometry, &mut unchanged)
        .map_err(CodecError::from)?;
    ir.model
        .extend_rewritten(state.model, &mut unchanged)
        .map_err(CodecError::from)?;
    losses.extend(state.notes);
    if state.merged_parts != 0 {
        losses.push(CatiaLossCode::AssemblyComponentRecordsOmitted.note(format!(
            "{} placed part document(s) are read as component files with their geometry and \
             model records; their design records, native records, and source annotations are \
             not merged, and their decodes state {} loss note(s)",
            state.merged_parts, state.merged_part_losses
        )));
    }
    if state.unopened_occurrences != 0 {
        let located = state
            .unopened
            .iter()
            .filter(|container| state.siblings.0.contains_key(container))
            .count();
        losses.push(CatiaLossCode::AssemblyComponentsExternal.note(format!(
            "{} instance(s) place {} document(s) that the decode does not open; {located} of \
             them are located beside the input by product container identifier",
            state.unopened_occurrences,
            state.unopened.len()
        )));
    }
    if state.assumed_paths != 0 {
        losses.push(CatiaLossCode::AssemblyDocumentPathAssumed.note(format!(
            "{} placed document(s) have more than one sibling file with their product container \
             identifier; the first file in name order is stated",
            state.assumed_paths
        )));
    }
    if state.unread_placements != 0 {
        losses.push(CatiaLossCode::AssemblyPlacementUnread.note(format!(
            "{} instance(s) store a placement that is not twelve finite slots; their occurrences \
             carry no placement",
            state.unread_placements
        )));
    }
    if state.assumed_axis_orders != 0 {
        losses.push(CatiaLossCode::AssemblyPlacementAxisOrderAssumed.note(format!(
            "{} placement(s) have a rotation that is not symmetric; the nine axis slots are read \
             as the images of the X, Y, and Z axes",
            state.assumed_axis_orders
        )));
    }
    Ok(Some(ProductTransfer {
        component_files: state.digests,
        geometry_merged,
    }))
}

/// Moves records between documents of one scope.
struct Unchanged;

impl EntityRewrite for Unchanged {
    type Error = CodecError;

    fn rewrite<T: cadmpeg_ir::schema::rewrite::typed::RewriteIdentities>(
        &mut self,
        entity: T,
    ) -> Result<T, Self::Error> {
        Ok(entity)
    }
}

#[cfg(test)]
mod tests;
