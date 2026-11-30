// SPDX-License-Identifier: Apache-2.0
//! Edge-layer transfer: curve-plan merging, support resolution, and the
//! edge/curve/procedural-curve emit pass.

use std::collections::{BTreeMap, HashMap, HashSet};

use cadmpeg_ir::document::CadIr;
use cadmpeg_ir::geometry::intersection_curves::{IntcurveSupportContext, IntcurveSupportSide};
use cadmpeg_ir::geometry::pcurve::PcurveGeometry;
use cadmpeg_ir::geometry::procedural_curves::{
    DirectedParameterRange, ProceduralCurveDefinition, SupportPcurve,
};
use cadmpeg_ir::geometry::surface_curves::SurfaceCurveFamily;
use cadmpeg_ir::geometry::{Curve, CurveGeometry, ProceduralCurve, SolvedCurveGeometry};
use cadmpeg_ir::ids::{CurveId, EdgeId, ProceduralCurveId, SurfaceId, VertexId};
use cadmpeg_ir::scalar::FiniteReal;
use cadmpeg_ir::topology::Edge;
use cadmpeg_ir::{AnnotationBuilder, Exactness};

use super::super::graph::{bounded_occurrence_range, B5Graph};
use super::{annotate, B5Support, CurvePlan, SurfacePlan, TransferPlan};
use crate::assemble::cgm_source;
use crate::math::distance;

const EPS_SUPPORT_ENDPOINT: f64 = 1.0e-6;

pub(super) fn merge_curve_plan(
    plans: &mut HashMap<u32, CurvePlan>,
    conflicts: &mut HashSet<u32>,
    edge: u32,
    candidate: CurvePlan,
) {
    if conflicts.contains(&edge) {
        return;
    }
    let Some(existing) = plans.get_mut(&edge) else {
        plans.insert(edge, candidate);
        return;
    };
    let range_conflict = existing
        .parameter_range
        .zip(candidate.parameter_range)
        .is_some_and(|(left, right)| left != right);
    let cache_tolerance_conflict = existing
        .cache_fit_tolerance
        .zip(candidate.cache_fit_tolerance)
        .is_some_and(|(left, right)| left != right);
    if existing.geometry != candidate.geometry || range_conflict || cache_tolerance_conflict {
        conflicts.insert(edge);
        plans.remove(&edge);
        return;
    }
    if existing.parameter_range.is_none() {
        existing.parameter_range = candidate.parameter_range;
    }
    if existing.cache_fit_tolerance.is_none() {
        existing.cache_fit_tolerance = candidate.cache_fit_tolerance;
    }
}

fn curve_plan_parameter_range(plan: &CurvePlan) -> Option<[f64; 2]> {
    plan.parameter_range.or_else(|| {
        let Some(SolvedCurveGeometry::Nurbs(curve)) = plan.geometry.solved() else {
            return None;
        };
        let degree = usize::try_from(curve.degree()).ok()?;
        Some([
            *curve.knots().get(degree)?,
            *curve
                .knots()
                .len()
                .checked_sub(degree + 1)
                .and_then(|index| curve.knots().get(index))?,
        ])
    })
}

pub(super) fn ordered_subrange(
    parameters: [FiniteReal; 2],
    domain: [FiniteReal; 2],
) -> Option<[FiniteReal; 2]> {
    let parameters = bounded_occurrence_range(parameters, domain)?;
    Some(if parameters[0] < parameters[1] {
        parameters
    } else {
        [parameters[1], parameters[0]]
    })
}

/// Curve parameter interval of an edge defined by its supports: the first
/// support's interval when it increases and every support shares it, else
/// `[0, 1]` with each support mapped onto it.
fn support_parameter_range(first: &B5Support, supports: &[B5Support]) -> [f64; 2] {
    if first.2[0] < first.2[1] && supports.iter().skip(1).all(|support| support.2 == first.2) {
        first.2.map(FiniteReal::get)
    } else {
        [0.0, 1.0]
    }
}

/// Maximum number of spans in the polyline cache fitted to one support-defined
/// edge.
// resource-cap: MAX_SUPPORT_CURVE_CACHE_SPANS = 2
const MAX_SUPPORT_CURVE_CACHE_SPANS: usize = 512;

/// Fit a degree-1 cache through exact lifts of the first support of a
/// two-surface edge that has no solved 3D curve. A span halves while its midpoint lies farther
/// than `POINT_TOLERANCE` from its chord and the span cap allows; the stated
/// fit tolerance is the largest remaining midpoint deviation. The cache uses
/// the parameter interval of the edge's support definition and must end on
/// `edge_points`.
pub(super) fn support_curve_cache(
    ctx: &cadmpeg_core::decode::DecodeContext<'_>,
    supports: &[B5Support],
    surfaces: &BTreeMap<u32, SurfacePlan>,
    pcurves: &BTreeMap<u32, (PcurveGeometry, bool, [FiniteReal; 2])>,
    edge_points: [[f64; 3]; 2],
) -> Result<Option<CurvePlan>, cadmpeg_core::CodecError> {
    const INITIAL_SPANS: u32 = 4;

    let Some(first @ (surface, pcurve, support_range)) = supports.first() else {
        return Ok(None);
    };
    let (Some(surface), Some((pcurve, _, _))) = (surfaces.get(surface), pcurves.get(pcurve)) else {
        return Ok(None);
    };
    let range = support_parameter_range(first, supports);
    let [r0, r1] = support_range.map(FiniteReal::get);
    let lift = |parameter: f64| -> Result<Option<[f64; 3]>, cadmpeg_core::CodecError> {
        let t = r0 + (parameter - range[0]) / (range[1] - range[0]) * (r1 - r0);
        let Some(uv) =
            cadmpeg_ir::eval::finite_or_refusal(cadmpeg_ir::eval::decode::outer_refusal(
                cadmpeg_ir::eval::decode::pcurve_uv(ctx, pcurve, t),
            )?)?
        else {
            return Ok(None);
        };
        Ok(
            cadmpeg_ir::eval::finite_or_refusal(cadmpeg_ir::eval::decode::outer_refusal(
                cadmpeg_ir::eval::decode::surface_point(ctx, &surface.geometry, uv.u, uv.v),
            )?)?
            .map(|point| {
                let point = point.get();
                [point.x, point.y, point.z]
            }),
        )
    };
    let mut samples = Vec::new();
    for step in 0..=INITIAL_SPANS {
        let parameter = if step == INITIAL_SPANS {
            range[1]
        } else {
            range[0] + (range[1] - range[0]) * f64::from(step) / f64::from(INITIAL_SPANS)
        };
        let Some(point) = lift(parameter)? else {
            return Ok(None);
        };
        samples.push((parameter, point));
    }
    let Some(&last) = samples.last() else {
        return Ok(None);
    };
    let deviation = loop {
        let mut refined = Vec::with_capacity(samples.len());
        let mut worst = 0.0_f64;
        let mut split = false;
        let mut spans = samples.len() - 1;
        for pair in samples.windows(2) {
            let [(t0, p0), (t1, p1)] = [pair[0], pair[1]];
            refined.push(pair[0]);
            let middle = 0.5 * (t0 + t1);
            let Some(point) = lift(middle)? else {
                return Ok(None);
            };
            let chord = std::array::from_fn(|axis| 0.5 * (p0[axis] + p1[axis]));
            let error = distance(point, chord);
            if !error.is_finite() {
                return Ok(None);
            }
            if error > super::POINT_TOLERANCE && spans < MAX_SUPPORT_CURVE_CACHE_SPANS {
                refined.push((middle, point));
                spans += 1;
                split = true;
            } else {
                worst = worst.max(error);
            }
        }
        refined.push(last);
        samples = refined;
        if !split {
            break worst;
        }
    };
    let (start, end) = (samples[0].1, samples[samples.len() - 1].1);
    if distance(start, edge_points[0]).max(distance(end, edge_points[1])) > super::POINT_TOLERANCE {
        return Ok(None);
    }
    let mut knots = vec![range[0]];
    knots.extend(samples.iter().map(|(parameter, _)| *parameter));
    knots.push(range[1]);
    let points = samples
        .into_iter()
        .map(|(_, [x, y, z])| cadmpeg_ir::math::Point3::new(x, y, z))
        .collect();
    let Ok(curve) =
        cadmpeg_ir::geometry::nurbs::NurbsCurve::from_lanes(1, knots, points, None, false)
    else {
        return Ok(None);
    };
    let Ok(fit_tolerance) = cadmpeg_ir::geometry::legacy_cache::FitTolerance::try_new(deviation)
    else {
        return Ok(None);
    };
    Ok(Some(CurvePlan {
        geometry: CurveGeometry::Solved(SolvedCurveGeometry::Nurbs(curve)),
        parameter_range: Some(range),
        cache_fit_tolerance: Some(fit_tolerance),
    }))
}

pub(super) fn b5_edge_support_definition(
    supports: &[B5Support],
    surface_ids: &HashMap<u32, SurfaceId>,
    pcurves: &BTreeMap<u32, (PcurveGeometry, bool, [FiniteReal; 2])>,
    solved_parameter_range: Option<[f64; 2]>,
) -> Option<(
    cadmpeg_ir::ids::IdentityNamespace,
    &'static str,
    ProceduralCurveDefinition,
)> {
    let ([first] | [first, _]) = supports else {
        return None;
    };
    if supports.iter().any(|(_, pcurve, range)| {
        pcurves
            .get(pcurve)
            .is_none_or(|(_, _, domain)| bounded_occurrence_range(*range, *domain).is_none())
    }) {
        return None;
    }
    let parameter_range =
        solved_parameter_range.unwrap_or_else(|| support_parameter_range(first, supports));
    let mut sides = std::array::from_fn(|_| IntcurveSupportSide {
        surface: None,
        pcurve: None,
    });
    for (side, (surface, pcurve, support_range)) in sides.iter_mut().zip(supports) {
        let surface_id = surface_ids.get(surface)?;
        side.surface = Some(surface_id.clone());
        let support_range = support_range.map(FiniteReal::get);
        let mapped_range = (support_range != parameter_range)
            .then(|| DirectedParameterRange::new(support_range).ok())
            .flatten();
        let (geometry, _, _) = pcurves.get(pcurve)?;
        side.pcurve = Some(SupportPcurve::new(geometry.clone(), mapped_range));
    }
    let context = IntcurveSupportContext::try_new(
        sides,
        parameter_range,
        std::array::from_fn(|_| Vec::new()),
    )
    .ok();
    let context = context?;
    if supports.len() == 2 && supports[0].0 != supports[1].0 {
        Some((
            cadmpeg_ir::identity_namespace!("catia", "b5", "intersection"),
            "two_surface_pcurve_intersection",
            ProceduralCurveDefinition::Intersection {
                context,
                discontinuity_flag: false,
                cache: None,
            },
        ))
    } else {
        Some((
            cadmpeg_ir::identity_namespace!("catia", "b5", "surface-curve"),
            "parametric_surface_curve",
            ProceduralCurveDefinition::SurfaceCurve {
                family: SurfaceCurveFamily::Parametric {
                    context,
                    tail: None,
                },
            },
        ))
    }
}

pub(super) fn b5_supports_follow_edge(
    ctx: &cadmpeg_core::decode::DecodeContext<'_>,
    supports: &[B5Support],
    endpoints: [[f64; 3]; 2],
    tolerances: [f64; 2],
    surfaces: &BTreeMap<u32, SurfacePlan>,
    pcurves: &BTreeMap<u32, (PcurveGeometry, bool, [FiniteReal; 2])>,
) -> Result<bool, cadmpeg_core::CodecError> {
    for support in supports {
        let Some([start, end]) = b5_support_endpoints(ctx, support, surfaces, pcurves)? else {
            return Ok(false);
        };
        if !(distance(start, endpoints[0]) <= tolerances[0]
            && distance(end, endpoints[1]) <= tolerances[1])
        {
            return Ok(false);
        }
    }
    Ok(true)
}

pub(super) fn orient_b5_supports_to_edge(
    ctx: &cadmpeg_core::decode::DecodeContext<'_>,
    supports: &mut [B5Support],
    endpoints: [[f64; 3]; 2],
    tolerances: [f64; 2],
    surfaces: &BTreeMap<u32, SurfacePlan>,
    pcurves: &BTreeMap<u32, (PcurveGeometry, bool, [FiniteReal; 2])>,
) -> Result<(), cadmpeg_core::CodecError> {
    for support in supports {
        let Some([start, end]) = b5_support_endpoints(ctx, support, surfaces, pcurves)? else {
            continue;
        };
        let forward_residuals = [distance(start, endpoints[0]), distance(end, endpoints[1])];
        let reversed_residuals = [distance(end, endpoints[0]), distance(start, endpoints[1])];
        let forward = forward_residuals
            .iter()
            .zip(tolerances)
            .all(|(residual, tolerance)| *residual <= tolerance);
        let reversed = reversed_residuals
            .iter()
            .zip(tolerances)
            .all(|(residual, tolerance)| *residual <= tolerance);
        let reversed_is_closer = reversed_residuals[0].max(reversed_residuals[1])
            < forward_residuals[0].max(forward_residuals[1]);
        if reversed && (!forward || reversed_is_closer) {
            support.2.swap(0, 1);
        }
    }
    Ok(())
}

pub(super) fn b5_supports_agree(
    ctx: &cadmpeg_core::decode::DecodeContext<'_>,
    supports: &[B5Support],
    surfaces: &BTreeMap<u32, SurfacePlan>,
    pcurves: &BTreeMap<u32, (PcurveGeometry, bool, [FiniteReal; 2])>,
) -> Result<bool, cadmpeg_core::CodecError> {
    let mut supports = supports.iter();
    let Some(first) = supports.next() else {
        return Ok(false);
    };
    let Some(reference) = b5_support_endpoints(ctx, first, surfaces, pcurves)? else {
        return Ok(false);
    };
    for support in supports {
        let Some(candidate) = b5_support_endpoints(ctx, support, surfaces, pcurves)? else {
            return Ok(false);
        };
        let endpoint_error =
            distance(reference[0], candidate[0]).max(distance(reference[1], candidate[1]));
        if endpoint_error
            .partial_cmp(&EPS_SUPPORT_ENDPOINT)
            .is_none_or(std::cmp::Ordering::is_gt)
        {
            return Ok(false);
        }
    }
    Ok(true)
}

pub(super) fn b5_support_endpoints(
    ctx: &cadmpeg_core::decode::DecodeContext<'_>,
    (surface, pcurve, range): &(u32, u32, [FiniteReal; 2]),
    surfaces: &BTreeMap<u32, SurfacePlan>,
    pcurves: &BTreeMap<u32, (PcurveGeometry, bool, [FiniteReal; 2])>,
) -> Result<Option<[[f64; 3]; 2]>, cadmpeg_core::CodecError> {
    let Some(surface) = surfaces.get(surface) else {
        return Ok(None);
    };
    let Some((pcurve, _, domain)) = pcurves.get(pcurve) else {
        return Ok(None);
    };
    if bounded_occurrence_range(*range, *domain).is_none() {
        return Ok(None);
    }
    let lifted = range.map(
        |parameter| -> Result<Option<[f64; 3]>, cadmpeg_core::CodecError> {
            let Some(uv) =
                cadmpeg_ir::eval::finite_or_refusal(cadmpeg_ir::eval::decode::outer_refusal(
                    cadmpeg_ir::eval::decode::pcurve_uv(ctx, pcurve, parameter.get()),
                )?)?
            else {
                return Ok(None);
            };
            // A non-finite support point is compared as a finite one is.
            let point = match cadmpeg_ir::eval::decode::outer_refusal(
                cadmpeg_ir::eval::decode::surface_point(ctx, &surface.geometry, uv.u, uv.v),
            )? {
                Ok(point) => point.get(),
                Err(failure) => match failure.non_finite()? {
                    Some(point) => point,
                    None => return Ok(None),
                },
            };
            Ok(Some([point.x, point.y, point.z]))
        },
    );
    let [start, end] = lifted;
    let [Some(start), Some(end)] = [start?, end?] else {
        return Ok(None);
    };
    Ok(Some([start, end]))
}

pub(super) fn b5_supports_follow_curve(
    ctx: &cadmpeg_core::decode::DecodeContext<'_>,
    supports: &[B5Support],
    curve: &CurvePlan,
    surfaces: &BTreeMap<u32, SurfacePlan>,
    pcurves: &BTreeMap<u32, (PcurveGeometry, bool, [FiniteReal; 2])>,
) -> Result<bool, cadmpeg_core::CodecError> {
    const EXACT_TOLERANCE: f64 = 1.0e-6;

    let Some(range) = curve_plan_parameter_range(curve) else {
        return Ok(false);
    };
    let solved = range.map(|parameter| -> Result<_, cadmpeg_core::CodecError> {
        Ok(cadmpeg_ir::eval::finite_or_refusal(
            cadmpeg_ir::eval::decode::outer_refusal(cadmpeg_ir::eval::decode::curve_point(
                ctx,
                &curve.geometry,
                parameter,
            ))?,
        )?)
    });
    let [start, end] = solved;
    let [Some(solved_start), Some(solved_end)] = [start?, end?] else {
        return Ok(false);
    };
    for support in supports {
        let Some([start, end]) = b5_support_endpoints(ctx, support, surfaces, pcurves)? else {
            return Ok(false);
        };
        let endpoint_error = distance([solved_start.x, solved_start.y, solved_start.z], start)
            .max(distance([solved_end.x, solved_end.y, solved_end.z], end));
        if endpoint_error
            .partial_cmp(&EXACT_TOLERANCE)
            .is_none_or(std::cmp::Ordering::is_gt)
        {
            return Ok(false);
        }
    }
    Ok(true)
}

/// Emit the edges, their lifted 3D curves, and any procedural curve
/// definitions, returning the map from native edge id to emitted [`EdgeId`].
pub(super) fn emit_edges(
    ir: &mut CadIr,
    annotations: &mut AnnotationBuilder<impl cadmpeg_ir::annotations::AnnotationStorage>,
    graph: &B5Graph,
    payload: &cadmpeg_ir::ids::UnknownId,
    plan: &mut TransferPlan,
    surface_ids: &HashMap<u32, SurfaceId>,
    admission: &mut crate::families::FamilyEntityAdmission<'_, '_>,
) -> Result<HashMap<u32, EdgeId>, cadmpeg_core::CodecError> {
    let mut edge_id_map = HashMap::new();
    let edge_ids = std::mem::take(&mut plan.edge_ids);
    for edge_id in edge_ids {
        let index = cadmpeg_core::decode::index_from_u32(edge_id);
        let id = crate::resource::compose_index_id(
            &cadmpeg_ir::identity_namespace!("catia", "b5", "edge"),
            index,
            EdgeId::mint,
        )?;
        let curve_id = crate::resource::compose_index_id(
            &cadmpeg_ir::identity_namespace!("catia", "b5", "curve"),
            index,
            CurveId::mint,
        )?;
        let endpoints = graph.vertices.edges()[&edge_id]
            .map(|vertex| vertex.combined_index(graph.vertices.raw_points().len()));
        let curve_plan = if let Some(plan) = plan.edge_curve_plan.remove(&edge_id) {
            plan
        } else {
            CurvePlan {
                geometry: CurveGeometry::Solved(SolvedCurveGeometry::Unknown {
                    record: Some(payload.clone()),
                }),
                parameter_range: None,
                cache_fit_tolerance: None,
            }
        };

        let helix = plan.edge_helix_plan.remove(&edge_id);
        let edge_range = curve_plan.parameter_range;
        let support_curve_range = curve_plan_parameter_range(&curve_plan);
        let cache_fit_tolerance = curve_plan.cache_fit_tolerance;
        let geometry = curve_plan.geometry;
        annotate(
            annotations,
            &curve_id,
            "object_stream_b5_03",
            "pcurve_lifted_3d_curve",
            if matches!(
                geometry,
                CurveGeometry::Solved(SolvedCurveGeometry::Unknown { .. })
            ) {
                Exactness::Unknown
            } else {
                Exactness::Derived
            },
        )?;
        if !matches!(
            geometry,
            CurveGeometry::Solved(SolvedCurveGeometry::Unknown { .. })
        ) {
            annotations.derived(&curve_id, "geometry")?;
        }
        let model_curve_id = curve_id.clone();
        admission.charge()?;
        ir.geometry.curves.push(Curve {
            parameter_range: None,
            id: model_curve_id,
            geometry,
            source_object: Some(cgm_source("edge", edge_id)?),
            native_ref: None,
        });
        let procedural = if let Some(helix) = helix {
            Some((
                cadmpeg_ir::identity_namespace!("catia", "b5", "helix"),
                "cylinder_parametric_helix",
                helix.definition,
            ))
        } else if plan.exact_support_edges.contains(&edge_id)
            && plan.exact_support_curves.contains(&edge_id)
        {
            if let Some(supports) = plan.edge_support_plan.get(&edge_id) {
                b5_edge_support_definition(
                    supports,
                    surface_ids,
                    &plan.pcurve_plan,
                    support_curve_range,
                )
            } else {
                None
            }
        } else {
            None
        };
        // An edge whose curve is only the lift of its supports runs over the
        // interval its support definition states.
        let edge_range = edge_range.or_else(|| {
            let supports = plan.edge_support_plan.get(&edge_id)?;
            procedural.as_ref()?;
            Some(support_parameter_range(supports.first()?, supports))
        });
        if let Some((namespace, tag, definition)) = procedural {
            let procedural_id =
                crate::resource::compose_index_id(&namespace, index, ProceduralCurveId::mint)?;
            annotate(
                annotations,
                &procedural_id,
                "object_stream_b5_03",
                tag,
                Exactness::Derived,
            )?;
            annotations.derived(&procedural_id, "definition")?;
            let mut definition = definition;
            if let Some(tolerance) = cache_fit_tolerance {
                definition
                    .set_legacy_cache(cadmpeg_ir::geometry::legacy_cache::LegacyCache::new(
                        tolerance,
                    ))
                    .map_err(cadmpeg_core::CodecError::malformed)?;
            }
            // A curve with no solved form is its construction alone; an
            // unknown solved form would stand as a cache in front of it.
            if let Some(curve) = ir.geometry.curves.last_mut() {
                if matches!(
                    curve.geometry,
                    CurveGeometry::Solved(SolvedCurveGeometry::Unknown { .. })
                ) {
                    curve.geometry = CurveGeometry::Procedural {
                        construction: procedural_id.clone(),
                        cache: None,
                    };
                }
            }
            let procedural = ProceduralCurve::new(procedural_id, definition);

            let owner = curve_id.clone();
            admission.charge()?;
            let _attached = ir.geometry.add_procedural_curve(&owner, procedural);
        }
        annotate(
            annotations,
            &id,
            "object_stream_b5_03",
            "5e_edge",
            Exactness::ByteExact,
        )?;
        for field in ["ends.start", "ends.end"] {
            annotations.derived(&id, field)?;
        }
        if edge_range.is_some() {
            annotations.derived(&id, "carrier.param_range")?;
        }
        let map_id = id.clone();
        edge_id_map.insert(edge_id, map_id);
        let start = crate::resource::compose_index_id(
            &cadmpeg_ir::identity_namespace!("catia", "b5", "vertex"),
            endpoints[0],
            VertexId::mint,
        )?;
        let end = crate::resource::compose_index_id(
            &cadmpeg_ir::identity_namespace!("catia", "b5", "vertex"),
            endpoints[1],
            VertexId::mint,
        )?;
        admission.charge()?;
        ir.geometry.edges.push(Edge {
            id,
            carrier: cadmpeg_ir::topology::EdgeCarrier::new(Some(curve_id), edge_range)
                .map_err(cadmpeg_core::CodecError::malformed)?,
            ends: Some(cadmpeg_ir::topology::EdgeEnds::new(start, end)),
            tolerance: None,
            native_ref: None,
        });
    }
    Ok(edge_id_map)
}

#[cfg(test)]
mod endpoint_admission_tests {
    use super::b5_support_endpoints;
    use crate::families::b5::transfer::SurfacePlan;
    use cadmpeg_ir::geometry::pcurve::{LinePcurve, PcurveGeometry};
    use cadmpeg_ir::geometry::{SolvedSurfaceGeometry, SurfaceGeometry};
    use cadmpeg_ir::math::{Point2, Point3, Vector3};
    use std::collections::BTreeMap;

    #[test]
    fn b5_support_endpoints_propagate_caller_depth_refusal() {
        let surfaces = BTreeMap::from([(
            10,
            SurfacePlan {
                geometry: SurfaceGeometry::Solved(SolvedSurfaceGeometry::Plane(
                    cadmpeg_ir::geometry::analytic::PlaneSurface::try_new(
                        Point3::new(0.0, 0.0, 0.0),
                        Vector3::new(0.0, 0.0, 1.0),
                        Vector3::new(1.0, 0.0, 0.0),
                    )
                    .expect("plane"),
                )),
                procedure: None,
            },
        )]);
        let range = crate::test_support::test_b5::finite_pair([0.0, 1.0]);
        let pcurves = BTreeMap::from([(
            20,
            (
                PcurveGeometry::Line(
                    LinePcurve::try_new(Point2::new(0.0, 0.0), Point2::new(1.0, 0.0))
                        .expect("line"),
                ),
                false,
                range,
            ),
        )]);
        crate::test_support::with_depth_limit(0, |ctx| {
            let error = b5_support_endpoints(ctx, &(10, 20, range), &surfaces, &pcurves)
                .expect_err("caller depth refuses surface evaluation");
            let cadmpeg_core::CodecError::ResourceLimit(limit) = error else {
                panic!("resource refusal required")
            };
            assert_eq!(
                limit.dimension,
                cadmpeg_core::decode::ResourceDimension::RecursionDepth
            );
            assert_eq!(ctx.resource_refusal(), Some(limit));
        });
    }
}
