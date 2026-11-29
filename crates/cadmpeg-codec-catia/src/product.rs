// SPDX-License-Identifier: Apache-2.0
//! Product structure of a product document: the root product, its
//! instances, their placements, and the documents the instances place
//! ([spec §7.9](https://github.com/cadmpeg/cadmpeg/blob/main/docs/formats/catia.md#79-product-structure)).

use std::collections::{BTreeMap, BTreeSet, HashMap};

use cadmpeg_core::decode::{DecodeContext, View};
use cadmpeg_core::CodecError;
use cadmpeg_ir::document::CadIr;
use cadmpeg_ir::ids::{IdentityKey, OccurrenceId, ProductDefinitionId};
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

/// The identifier of the `CATProdCont` declaration in the outer `Data`
/// stream of `file`: the identity that a document link of another document
/// stores for this one.
pub(crate) fn product_container_id(file: &[u8]) -> Option<ContainerId> {
    let stream = crate::container::outer_data_stream(file)?;
    let name = memchr::memmem::find(&stream, PRODUCT_CONTAINER_NAME)?;
    let span = stream.get(name..)?;
    let span = span.get(..span.len().min(DECLARATION_NAME_SPAN))?;
    let marker = memchr::memmem::find(span, &DECLARATION_IDENTIFIER_LEAD)?;
    let start = name + marker + DECLARATION_IDENTIFIER_LEAD.len();
    Some(ContainerId(stream.get(start..start + 16)?.try_into().ok()?))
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
                [0xe6, rest @ ..] => (
                    f64::from_le_bytes(rest.get(..8)?.try_into().ok()?),
                    rest.get(8..)?,
                ),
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
        entity: u32::from_le_bytes(entity.try_into().ok()?),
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

#[derive(Default)]
struct Transfer {
    definitions: Vec<ProductDefinition>,
    occurrences: Vec<Occurrence>,
    documents: BTreeMap<DocumentLink, ProductDefinitionId>,
    external_occurrences: usize,
    unread_placements: usize,
    assumed_axis_orders: usize,
}

impl Transfer {
    fn definition_id(key: std::fmt::Arguments<'_>) -> Result<ProductDefinitionId, CodecError> {
        Ok(ProductDefinitionId::compose(
            &cadmpeg_ir::identity_namespace!("catia", "model", "product-definition"),
            identity_key(key)?,
        ))
    }

    /// States the occurrences of `instances` and returns their identities.
    fn occurrences(
        &mut self,
        ctx: &DecodeContext<'_>,
        graph_offset: u64,
        instances: &[Instance],
    ) -> Result<Vec<OccurrenceId>, CodecError> {
        let mut owned = Vec::with_capacity(instances.len());
        for instance in instances {
            let prototype = match &instance.prototype {
                Prototype::Document(link) => {
                    self.external_occurrences += 1;
                    match self.documents.get(link) {
                        Some(definition) => definition.clone(),
                        None => {
                            let id = Self::definition_id(format_args!(
                                "document-{}-{}",
                                link.container, link.entity
                            ))?;
                            ctx.charge_entities(1, "admit CATIA external product definition")?;
                            self.definitions.push(ProductDefinition::new(
                                id.clone(),
                                Storage::External(
                                    ExternalDocument::document_id(link.container.to_string())
                                        .with_object(link.entity.to_string()),
                                ),
                            ));
                            self.documents.insert(*link, id.clone());
                            id
                        }
                    }
                }
                Prototype::Component(nested) => {
                    let id = Self::definition_id(format_args!(
                        "component-{graph_offset}-{}",
                        instance.entity_id
                    ))?;
                    ctx.charge_entities(1, "admit CATIA component definition")?;
                    let mut definition = ProductDefinition::new(id.clone(), Storage::Embedded);
                    definition.kind = Some(ProductDefinitionKind::Assembly);
                    definition.native_ref = Some(instance.entity_record.clone());
                    definition.occurrences = self.occurrences(ctx, graph_offset, nested)?;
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
                &cadmpeg_ir::identity_namespace!("catia", "model", "occurrence"),
                identity_key(format_args!(
                    "instance-{graph_offset}-{}",
                    instance.entity_id
                ))?,
            );
            ctx.charge_entities(1, "admit CATIA product occurrence")?;
            let mut occurrence = Occurrence::new(id.clone(), prototype, placement);
            occurrence.name.clone_from(&instance.name);
            occurrence.native_ref = Some(instance.entity_record.clone());
            self.occurrences.push(occurrence);
            owned.push(id);
        }
        Ok(owned)
    }
}

/// States the product structure of the document in `ir`: the root
/// definition with its part number, one occurrence for each instance, and
/// one definition for each placed document or component. Returns whether an
/// occurrence was stated.
pub(crate) fn transfer(
    ctx: &DecodeContext<'_>,
    ir: &mut CadIr,
    file: &[u8],
    native: &CatiaNative,
    losses: &mut Vec<LossNote>,
) -> Result<bool, CodecError> {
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
        return Ok(false);
    };
    let mut state = Transfer::default();
    let owned = state.occurrences(ctx, structure.graph_offset, &structure.instances)?;
    let document = product_container_id(file).map_or_else(ExternalDocument::default, |id| {
        ExternalDocument::document_id(id.to_string()).with_object(structure.root_entity.to_string())
    });
    let root = ir
        .state_root_definition(ctx, Transfer::definition_id(format_args!("root"))?, document)?
        .ok_or_else(|| CodecError::malformed("CATIA product decode states no root definition"))?;
    root.kind = Some(ProductDefinitionKind::Assembly);
    root.part_number.clone_from(&structure.part_number);
    root.occurrences.extend(owned);
    ir.model.product_definitions.extend(state.definitions);
    ir.model.occurrences.extend(state.occurrences);
    if state.external_occurrences != 0 {
        losses.push(CatiaLossCode::AssemblyComponentsExternal.note(format!(
            "{} instance(s) place {} document(s) by container identifier; the documents are not \
             opened",
            state.external_occurrences,
            state.documents.len()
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
    Ok(true)
}

#[cfg(test)]
mod tests;
