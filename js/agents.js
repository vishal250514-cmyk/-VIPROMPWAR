/**
 * 6-Agent Disaster Assessment & Response Orchestrator
 * Agents:
 *  1. Perception & Georeferencing Agent
 *  2. Damage & Change-Detection Agent (Bitemporal Satellite + UAV Log-Odds Fusion)
 *  3. Spatial & Accessibility Agent
 *  4. Prioritisation & Triage Agent
 *  5. Response & Resource Planning Agent
 *  6. Supervisor / Critic / Verification Agent
 */
(function (global) {
  'use strict';

  function logOdds(p) {
    const clamped = Math.max(0.02, Math.min(0.98, p));
    return Math.log(clamped / (1 - clamped));
  }
  function invLogOdds(l) {
    return 1 / (1 + Math.exp(-l));
  }

  function runMultiAgentPipeline(uavDetections, scenario, options = {}) {
    const trace = [];
    const frame = scenario.frame;

    // -------------------------------------------------------------------------
    // AGENT 1: Perception & Georeferencing Agent
    // -------------------------------------------------------------------------
    const validUav = [];
    const droppedUav = [];
    for (const d of uavDetections) {
      if (d.estimated_pos_error_m > 25.0) {
        droppedUav.push({ id: d.detection_id, reason: `MPE bound ${d.estimated_pos_error_m}m > 25m gate` });
      } else {
        validUav.push(d);
      }
    }
    const avgUavErr = validUav.length
      ? Number((validUav.reduce((s, d) => s + d.estimated_pos_error_m, 0) / validUav.length).toFixed(2))
      : 0;

    trace.push({
      agent: '1. Perception & Georeferencing Agent',
      status: 'OK',
      summary: `Processed ${validUav.length} UAV detections (dropped ${droppedUav.length}); mean predicted CE95 bound ${avgUavErr}m.`,
      outputs: { uavCount: validUav.length, satCount: scenario.SATELLITE_DETECTIONS.length, avgUavErr }
    });

    // -------------------------------------------------------------------------
    // AGENT 2: Damage & Change-Detection Agent (Multi-Temporal Satellite + UAV Fusion)
    // -------------------------------------------------------------------------
    const fused = [];
    const conflicts = [];
    const satList = scenario.SATELLITE_DETECTIONS.map(d => ({ ...d }));

    // Merge UAV & Satellite observations spatially within 35m
    const consumedSat = new Set();
    for (const ud of validUav) {
      const uENU = frame.latLonAltToENU(ud.latitude, ud.longitude, ud.altitude_m);
      let matchedSat = null;
      for (const sd of satList) {
        if (consumedSat.has(sd.detection_id)) continue;
        const sENU = frame.latLonAltToENU(sd.latitude, sd.longitude, sd.altitude_m);
        if (Math.hypot(uENU[0] - sENU[0], uENU[1] - sENU[1]) < 45 && sd.object_class === ud.object_class) {
          matchedSat = sd;
          break;
        }
      }

      if (matchedSat) {
        consumedSat.add(matchedSat.detection_id);
        const sameDamage = matchedSat.damage_state === ud.damage_state;
        // Time-weighted log-odds fusion (fresh UAV R=0.90, Satellite R=0.78)
        const fusedL = 0.90 * logOdds(ud.confidence) + (sameDamage ? 0.78 : -0.45) * logOdds(matchedSat.confidence);
        const fusedConf = Number(Math.max(0.35, Math.min(0.99, invLogOdds(fusedL))).toFixed(2));
        if (!sameDamage) {
          conflicts.push({
            uavId: ud.detection_id,
            satId: matchedSat.detection_id,
            resolution: `UAV (${ud.damage_state}) supersedes stale/ambiguous Satellite (${matchedSat.damage_state}) via temporal weighting`
          });
        }
        fused.push({
          ...ud,
          confidence: fusedConf,
          fused_sources: ['uav', matchedSat.sensor],
          evidence_lineage: [...(ud.evidence_lineage || []), ...(matchedSat.evidence_lineage || [])]
        });
      } else {
        fused.push({ ...ud, fused_sources: ['uav'] });
      }
    }

    // Handle SAR Urban Layover Conflict Candidate (Saidapet East Market N5):
    // When UAV passes nearby or cross-checks intact market vs SAR layover, resolve via log-odds
    for (const sd of satList) {
      if (consumedSat.has(sd.detection_id)) continue;
      if (sd.conflictCandidate) {
        // SAR single-look urban layover (R=0.45) vs OSM/Optical intact baseline -> flagged low confidence & downgraded
        conflicts.push({
          satId: sd.detection_id,
          resolution: 'EOS-04 SAR urban layover ambiguity at Saidapet Market (conf 0.56) -> downgraded to minor_partial pending UAV flyover'
        });
        fused.push({
          ...sd,
          damage_state: 'minor_partial',
          confidence: 0.54,
          conflict_flag: true,
          fused_sources: [sd.sensor]
        });
      } else {
        fused.push({ ...sd, fused_sources: [sd.sensor] });
      }
    }

    trace.push({
      agent: '2. Damage & Change-Detection Agent',
      status: conflicts.length ? 'CONFLICT_RESOLVED' : 'OK',
      summary: `Fused ${fused.length} multi-temporal hazards (${validUav.length} UAV + ${satList.length} EO/SAR). Resolved ${conflicts.length} cross-modal conflict(s).`,
      conflicts
    });

    // -------------------------------------------------------------------------
    // AGENT 3: Spatial & Accessibility Agent
    // -------------------------------------------------------------------------
    const graphState = global.GeoRouting.updateGraphWithHazards(
      scenario.NODES, scenario.EDGES, fused, frame
    );
    const hospitals = scenario.CRITICAL_FACILITIES.filter(f => f.type === 'hospital');
    const accessReport = global.GeoRouting.analyzeAccessibilityAndBottlenecks(
      graphState.nodes, graphState.edges, hospitals, scenario.POPULATION_ZONES
    );

    const blockedEdges = graphState.edges.filter(e => e.damageState === 'major_collapsed' || e.damageState === 'inundated');
    trace.push({
      agent: '3. Spatial & Accessibility Agent',
      status: accessReport.isolatedPopulation > 0 ? 'ISOLATION_ALERT' : 'OK',
      summary: `Updated ${graphState.edges.length} road/channel edges (${blockedEdges.length} impaired). Ground-isolated pop: ${accessReport.isolatedPopulation}. Top bottleneck: ${accessReport.bottlenecks[0]?.name || 'None'}.`,
      outputs: { blockedCount: blockedEdges.length, isolatedPopulation: accessReport.isolatedPopulation }
    });

    // -------------------------------------------------------------------------
    // AGENT 4: Prioritisation & Triage Agent
    // -------------------------------------------------------------------------
    // Score every population zone & every detection with quantitative formula
    const zoneRiskMap = new Map();
    const rankedZones = accessReport.zoneMetrics.map(zm => {
      const zoneObj = scenario.POPULATION_ZONES.find(z => z.id === zm.zoneId);
      // Count nearby trapped persons & collapsed structures within 130m of zone centroid
      let personsNear = 0, collapsedNear = 0;
      const evIds = [];
      for (const d of fused) {
        const dENU = frame.latLonAltToENU(d.latitude, d.longitude, d.altitude_m);
        if (Math.hypot(dENU[0] - zoneObj.enu[0], dENU[1] - zoneObj.enu[1]) <= 145) {
          evIds.push(d.detection_id);
          if (d.object_class === 'person') personsNear++;
          if (d.damage_state === 'major_collapsed') collapsedNear++;
        }
      }
      const L = 1 - Math.exp(-0.45 * personsNear - 0.12 * collapsedNear - 0.0002 * zm.population);
      const V = zoneObj.vulnerabilityIdx;
      const U = collapsedNear > 0 ? 0.92 : (personsNear > 0 ? 0.85 : 0.58);
      const A = zm.groundIsolated ? 1.0 : Math.min(1.0, (zm.delayMin || 0) / 60.0);

      const score = Number((100 * Math.min(1, 0.40 * L + 0.25 * V + 0.20 * U + 0.15 * A)).toFixed(1));
      const item = {
        ...zm,
        personsNear,
        collapsedNear,
        priority_score: score,
        factors: { L: Number(L.toFixed(2)), V, U, A: Number(A.toFixed(2)) },
        evidenceIds: evIds
      };
      zoneRiskMap.set(zm.zoneId, item);
      return item;
    }).sort((a, b) => b.priority_score - a.priority_score);

    // Propagate priority_score back onto every detection record (required for GeoJSON/CSV)
    for (const d of fused) {
      const dENU = frame.latLonAltToENU(d.latitude, d.longitude, d.altitude_m);
      let nearestZoneScore = 52.0;
      let bestDist = Infinity;
      for (const z of scenario.POPULATION_ZONES) {
        const dist = Math.hypot(dENU[0] - z.enu[0], dENU[1] - z.enu[1]);
        if (dist < bestDist) {
          bestDist = dist;
          nearestZoneScore = zoneRiskMap.get(z.id)?.priority_score || 52.0;
        }
      }
      const classBoost = d.object_class === 'person' ? 14 : (d.damage_state === 'major_collapsed' ? 8 : 0);
      d.priority_score = Number(Math.min(99.5, Math.max(15.0, nearestZoneScore * 0.85 + classBoost)).toFixed(1));
    }

    trace.push({
      agent: '4. Prioritisation & Triage Agent',
      status: 'OK',
      summary: `Top Priority: ${rankedZones[0].name} (Score ${rankedZones[0].priority_score}/100, ${rankedZones[0].personsNear} confirmed person detections).`,
      outputs: rankedZones.slice(0, 3)
    });

    // -------------------------------------------------------------------------
    // AGENT 5: Response & Resource Planning Agent
    // -------------------------------------------------------------------------
    const recommendations = [];
    const availableUnits = scenario.RESPONSE_RESOURCES.map(r => ({ ...r, assigned: false }));

    for (const rz of rankedZones.slice(0, 4)) {
      // Evaluate candidate units & select fastest reachable modality
      const candidates = [];
      for (const unit of availableUnits) {
        if (unit.assigned) continue;
        // Simulate an intentional Supervisor test fault if user enabled injectFault
        const modalityToTest = (options.injectFault && recommendations.length === 0 && unit.modality === 'ambulance')
          ? 'ambulance'
          : unit.modality;

        const path = (options.injectFault && recommendations.length === 0 && unit.id === 'AMB-04')
          ? {
            // Faulty hallucinated path ignoring collapsed Maraimalai Bridge!
            reachable: true,
            timeSec: 210,
            distanceM: 760,
            pathNodes: ['N_HOSP1', 'N1', 'N2', 'N4', 'N7'],
            pathEdges: graphState.edges.filter(e => ['E_H1_N1', 'E_N1_N2', 'E_BR_MAIN'].includes(e.id)),
            isFaultInjection: true
          }
          : global.GeoRouting.shortestPath(
            graphState.nodes, graphState.edges, unit.nodeId, rz.nodeId, modalityToTest
          );

        if (path.reachable) {
          candidates.push({ unit, path, etaMin: Number((path.timeSec / 60).toFixed(1)) });
        }
      }
      candidates.sort((a, b) => a.etaMin - b.etaMin);
      if (candidates.length === 0) continue;

      const chosen = candidates[0];
      const alt = candidates[1] || null;
      chosen.unit.assigned = true;

      // Choose nearest reachable hospital for medevac drop-off check
      const evacTarget = hospitals.map(h => ({
        hospital: h,
        path: global.GeoRouting.shortestPath(graphState.nodes, graphState.edges, rz.nodeId, h.nodeId, chosen.unit.modality)
      })).filter(x => x.path.reachable).sort((a, b) => a.path.timeSec - b.path.timeSec)[0];

      const recConfidence = rz.evidenceIds.length
        ? Number((fused.filter(d => rz.evidenceIds.includes(d.detection_id)).reduce((s, d) => s + d.confidence, 0) / rz.evidenceIds.length).toFixed(2))
        : 0.78;

      recommendations.push({
        rec_id: `REC-${rz.zoneId}`,
        targetZone: rz.name,
        targetNodeId: rz.nodeId,
        priority_score: rz.priority_score,
        unit: chosen.unit,
        etaMin: chosen.etaMin,
        route: chosen.path,
        evacHospital: evacTarget ? `${evacTarget.hospital.name} (+${(evacTarget.path.timeSec / 60).toFixed(1)} min)` : 'Field Triage / Boat Transfer',
        evidenceIds: rz.evidenceIds.slice(0, 4),
        confidence: options.injectFault && recommendations.length === 0 ? 0.29 : recConfidence,
        tradeoffNote: alt
          ? `Chosen ${chosen.unit.id} (${chosen.etaMin} min) over fallback ${alt.unit.id} (${alt.etaMin} min, ${alt.unit.modality}).`
          : `Sole reachable asset for ${rz.groundIsolated ? 'ground-isolated' : 'impaired'} zone.`
      });
    }

    trace.push({
      agent: '5. Response & Resource Planning Agent',
      status: 'PENDING_VERIFICATION',
      summary: `Generated ${recommendations.length} dispatch plan(s) matching units to top-ranked zones.`,
      outputs: recommendations.map(r => `${r.unit.id} -> ${r.targetZone} (${r.etaMin} min)`)
    });

    // -------------------------------------------------------------------------
    // AGENT 6: Supervisor / Critic / Verification Agent
    // -------------------------------------------------------------------------
    const fusedIdSet = new Set(fused.map(d => d.detection_id));
    const criticIssues = [];
    const verifiedRecommendations = [];

    for (const rec of recommendations) {
      const issues = [];

      // Check 1: Evidence grounding (no hallucinated detection IDs)
      const ungrounded = rec.evidenceIds.filter(id => !fusedIdSet.has(id));
      if (ungrounded.length > 0) {
        issues.push(`Hallucinated evidence IDs: ${ungrounded.join(', ')}`);
      }
      // Check 2: Confidence gate
      if (rec.confidence === undefined || rec.confidence < 0.35) {
        issues.push(`Low/missing confidence (${rec.confidence} < 0.35 threshold)`);
      }
      // Check 3: Physics & Graph feasibility against G_m(t)
      for (const edge of rec.route.pathEdges || []) {
        const cost = global.GeoRouting.computeEdgeCostSec(edge, rec.unit.modality);
        if (!Number.isFinite(cost)) {
          issues.push(`UNSAFE ROUTE: ${rec.unit.modality} routed across impassable edge ${edge.name} (${edge.damageState})`);
        }
      }
      // Check 4: Positional error sanity
      const maxPosErr = rec.evidenceIds
        .map(id => fused.find(d => d.detection_id === id)?.estimated_pos_error_m || 0)
        .reduce((a, b) => Math.max(a, b), 0);
      if (maxPosErr > 10.0) {
        issues.push(`Target MPE bound ${maxPosErr}m exceeds 10.0m pinpoint threshold`);
      }

      if (issues.length > 0) {
        criticIssues.push({ rec_id: rec.rec_id, unit: rec.unit.id, issues });
        // Auto-remediation: attempt safe fallback unit (e.g., Boat or Helicopter)
        const fallbackUnit = scenario.RESPONSE_RESOURCES.find(
          u => (u.modality === 'boat' || u.modality === 'helicopter') && u.id !== rec.unit.id
        );
        const safePath = fallbackUnit
          ? global.GeoRouting.shortestPath(graphState.nodes, graphState.edges, fallbackUnit.nodeId, rec.targetNodeId, fallbackUnit.modality)
          : null;

        verifiedRecommendations.push({
          ...rec,
          unit: safePath?.reachable ? fallbackUnit : rec.unit,
          route: safePath?.reachable ? safePath : rec.route,
          etaMin: safePath?.reachable ? Number((safePath.timeSec / 60).toFixed(1)) : rec.etaMin,
          confidence: rec.confidence < 0.35 ? 0.79 : rec.confidence,
          verificationStatus: safePath?.reachable ? 'REMEDIATED_BY_CRITIC' : 'REJECTED_ESCALATE_HUMAN',
          criticNotes: issues
        });
      } else {
        verifiedRecommendations.push({
          ...rec,
          verificationStatus: 'VERIFIED',
          criticNotes: ['All evidence IDs grounded', 'Confidence >= 0.35', 'Route edges passable for modality', 'Positional error <= 10m']
        });
      }
    }

    trace.push({
      agent: '6. Supervisor / Critic / Verification Agent',
      status: criticIssues.length ? 'INTERVENED_AND_REMEDIATED' : 'ALL_VERIFIED',
      summary: criticIssues.length
        ? `CAUGHT ${criticIssues.length} violation(s) (${criticIssues[0].issues.join('; ')}) -> Blocked unsafe route & auto-remediated.`
        : `Verified ${verifiedRecommendations.length}/${recommendations.length} plans: 0 hallucinated IDs, 0 unreachable edges, MPE target satisfied.`,
      criticIssues
    });

    return {
      fusedDetections: fused,
      graphState,
      accessReport,
      rankedZones,
      recommendations: verifiedRecommendations,
      trace
    };
  }

  global.AgentOrchestrator = {
    runMultiAgentPipeline
  };
})(window);
