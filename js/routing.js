/**
 * Geospatial & Accessibility Reasoning Engine
 * Updates road edge weights by disaster hazard state & response modality,
 * runs Dijkstra shortest-path routing, computes isolation & bottleneck criticality.
 */
(function (global) {
  'use strict';

  const MODALITY_SPECS = {
    ambulance: {
      label: 'Standard Ambulance (2WD)',
      maxDepthM: 0.25,
      maxBlockage: 0.30,
      speedScale: 1.0,
      allowFloodedDeep: false,
      allowCollapsed: false
    },
    truck_4x4: {
      label: '4x4 High-Clearance Truck',
      maxDepthM: 0.75,
      maxBlockage: 0.65,
      speedScale: 0.85,
      allowFloodedDeep: false,
      allowCollapsed: false
    },
    boat: {
      label: 'Inflatable / Amphibious Boat',
      maxDepthM: 99.0,
      maxBlockage: 0.80,
      speedScale: 0.45,
      minWaterDepthForNavM: 0.35,
      allowFloodedDeep: true,
      allowCollapsed: false
    },
    foot_sar: {
      label: 'Foot SAR / NDRF Canine Team',
      maxDepthM: 0.90,
      maxBlockage: 0.95,
      speedScale: 0.14,
      allowFloodedDeep: false,
      allowCollapsed: true
    },
    helicopter: {
      label: 'Air Rescue / Helicopter',
      maxDepthM: 99.0,
      maxBlockage: 1.0,
      speedScale: 3.0,
      allowFloodedDeep: true,
      allowCollapsed: true
    }
  };

  /**
   * Compute dynamic edge traversal time (seconds) for a given modality.
   * Returns Infinity if impassable.
   */
  function computeEdgeCostSec(edge, modalityKey) {
    const spec = MODALITY_SPECS[modalityKey];
    if (!spec) return Infinity;

    if (modalityKey === 'helicopter') {
      // Air corridor speed ~ 45 m/s (~162 km/h)
      return edge.lengthM / 45.0;
    }

    const depth = edge.floodDepthM || 0;
    const blockage = edge.blockageRatio || 0;
    const state = edge.damageState || 'intact';

    if (state === 'major_collapsed' && !spec.allowCollapsed) {
      return Infinity;
    }
    if (blockage > spec.maxBlockage) {
      return Infinity;
    }

    if (modalityKey === 'boat') {
      // Boats can traverse flooded segments (or dry road portage < 120m with heavy penalty)
      if (depth >= spec.minWaterDepthForNavM) {
        return edge.lengthM / 5.5; // ~20 km/h water speed
      }
      if (edge.isWaterChannel) {
        return edge.lengthM / 6.0;
      }
      // Short portage across intact dry bridge/levee
      if (state !== 'major_collapsed' && edge.lengthM <= 180) {
        return edge.lengthM / 1.2 + 90; // 90s boat carry penalty
      }
      return Infinity;
    }

    if (depth > spec.maxDepthM) {
      return Infinity;
    }

    let gamma = 1.0;
    if (state === 'minor_partial') gamma *= 0.55;
    if (state === 'inundated') gamma *= 0.40;
    if (state === 'major_collapsed') gamma *= 0.18; // foot_sar scramble
    if (depth > 0.15) gamma *= Math.max(0.3, 1 - depth / (spec.maxDepthM + 0.25));
    gamma *= Math.max(0.25, 1 - 0.7 * blockage);

    const effSpeed = Math.max(0.6, edge.baseSpeedMps * spec.speedScale * gamma);
    const uncertaintyPenalty = (edge.hazardUncertainty || 0) * 18.0;
    return edge.lengthM / effSpeed + uncertaintyPenalty;
  }

  /**
   * Apply hazard detections (Agent 2 output) onto road network edges
   */
  function updateGraphWithHazards(baseNodes, baseEdges, fusedDetections, frame) {
    const nodeMap = new Map(baseNodes.map(n => [n.id, n]));
    const edges = baseEdges.map(e => ({
      ...e,
      damageState: 'intact',
      floodDepthM: e.baselineFloodM || 0,
      blockageRatio: 0,
      hazardUncertainty: 0,
      affectingDetectionIds: []
    }));

    for (const det of fusedDetections) {
      if (!['flooded_zone', 'debris_field', 'road_segment', 'building'].includes(det.object_class)) continue;
      if (det.damage_state === 'intact') continue;

      const detENU = frame.latLonAltToENU(det.latitude, det.longitude, det.altitude_m);
      const radiusM = det.object_class === 'flooded_zone'
        ? (det.radiusM || 85)
        : det.object_class === 'debris_field'
          ? (det.radiusM || 38)
          : 32;

      for (const edge of edges) {
        const u = nodeMap.get(edge.from);
        const v = nodeMap.get(edge.to);
        if (!u || !v) continue;

        const d = pointToSegmentDistM(detENU[0], detENU[1], u.enu[0], u.enu[1], v.enu[0], v.enu[1]);
        if (d <= radiusM + (det.estimated_pos_error_m || 5)) {
          edge.affectingDetectionIds.push(det.detection_id);
          edge.hazardUncertainty = Math.max(edge.hazardUncertainty, 1 - det.confidence);

          if (det.damage_state === 'inundated' || det.object_class === 'flooded_zone') {
            const estDepth = det.waterDepthM || (det.damage_state === 'inundated' ? 0.95 : 0.45);
            edge.floodDepthM = Math.max(edge.floodDepthM, estDepth);
            if (edge.damageState !== 'major_collapsed') {
              edge.damageState = 'inundated';
            }
          }
          if (det.object_class === 'debris_field' || det.object_class === 'road_segment') {
            if (det.damage_state === 'major_collapsed') {
              edge.damageState = 'major_collapsed';
              edge.blockageRatio = Math.max(edge.blockageRatio, 0.92);
            } else if (det.damage_state === 'minor_partial') {
              if (edge.damageState === 'intact') edge.damageState = 'minor_partial';
              edge.blockageRatio = Math.max(edge.blockageRatio, 0.42);
            }
          }
          if (edge.isBridge && det.damage_state === 'major_collapsed') {
            edge.damageState = 'major_collapsed';
            edge.blockageRatio = 1.0;
          }
        }
      }
    }

    return { nodes: baseNodes, edges };
  }

  function pointToSegmentDistM(px, py, ax, ay, bx, by) {
    const abx = bx - ax, aby = by - ay;
    const lenSq = abx * abx + aby * aby;
    if (lenSq < 1e-6) return Math.hypot(px - ax, py - ay);
    const t = Math.max(0, Math.min(1, ((px - ax) * abx + (py - ay) * aby) / lenSq));
    const cx = ax + t * abx, cy = ay + t * aby;
    return Math.hypot(px - cx, py - cy);
  }

  /**
   * Shortest Path via Dijkstra on undirected/bidirectional road + channel graph
   */
  function shortestPath(nodes, edges, startNodeId, goalNodeId, modalityKey, blockedEdgeOverride = null) {
    if (modalityKey === 'helicopter') {
      const s = nodes.find(n => n.id === startNodeId);
      const g = nodes.find(n => n.id === goalNodeId);
      if (!s || !g) return { reachable: false, timeSec: Infinity, pathNodes: [], pathEdges: [] };
      const dist = Math.hypot(s.enu[0] - g.enu[0], s.enu[1] - g.enu[1]);
      return {
        reachable: true,
        timeSec: dist / 45.0 + 120, // +2 min spool-up & LZ check
        distanceM: dist,
        pathNodes: [startNodeId, goalNodeId],
        pathEdges: []
      };
    }

    const adj = new Map();
    for (const n of nodes) adj.set(n.id, []);
    for (const e of edges) {
      if (blockedEdgeOverride && e.id === blockedEdgeOverride) continue;
      if (e.isWaterChannel && modalityKey !== 'boat') continue;
      const cost = computeEdgeCostSec(e, modalityKey);
      if (!Number.isFinite(cost)) continue;
      adj.get(e.from).push({ to: e.to, cost, edge: e });
      if (!e.oneWay) {
        adj.get(e.to).push({ to: e.from, cost, edge: e });
      }
    }

    const dist = new Map();
    const prev = new Map();
    const visited = new Set();
    for (const n of nodes) dist.set(n.id, Infinity);
    dist.set(startNodeId, 0);

    // Simple priority queue (graph < 200 nodes)
    while (true) {
      let u = null;
      let best = Infinity;
      for (const [id, d] of dist.entries()) {
        if (!visited.has(id) && d < best) {
          best = d;
          u = id;
        }
      }
      if (u === null || u === goalNodeId || !Number.isFinite(best)) break;
      visited.add(u);

      for (const nb of adj.get(u) || []) {
        if (visited.has(nb.to)) continue;
        const alt = best + nb.cost;
        if (alt < dist.get(nb.to)) {
          dist.set(nb.to, alt);
          prev.set(nb.to, { node: u, edge: nb.edge });
        }
      }
    }

    const totalSec = dist.get(goalNodeId);
    if (!Number.isFinite(totalSec)) {
      return { reachable: false, timeSec: Infinity, distanceM: Infinity, pathNodes: [], pathEdges: [] };
    }

    const pathNodes = [];
    const pathEdges = [];
    let cur = goalNodeId;
    let totalDist = 0;
    while (cur !== undefined) {
      pathNodes.unshift(cur);
      const p = prev.get(cur);
      if (!p) break;
      pathEdges.unshift(p.edge);
      totalDist += p.edge.lengthM;
      cur = p.node;
    }

    return { reachable: true, timeSec: totalSec, distanceM: totalDist, pathNodes, pathEdges };
  }

  /**
   * Compute bottleneck criticality across active edges connecting hospitals/depots to population sectors
   */
  function analyzeAccessibilityAndBottlenecks(nodes, edges, hospitals, zones) {
    const zoneMetrics = [];
    const edgeUsageCount = new Map();

    for (const z of zones) {
      let bestAmbulance = Infinity, best4x4 = Infinity, bestBoat = Infinity, bestPre = Infinity;
      let best4x4Edges = [];

      for (const h of hospitals) {
        const pre = shortestPath(nodes, edges.map(e => ({ ...e, damageState: 'intact', floodDepthM: 0, blockageRatio: 0 })), h.nodeId, z.nodeId, 'ambulance');
        if (pre.timeSec < bestPre) bestPre = pre.timeSec;

        const rAmb = shortestPath(nodes, edges, h.nodeId, z.nodeId, 'ambulance');
        if (rAmb.timeSec < bestAmbulance) bestAmbulance = rAmb.timeSec;

        const r4x4 = shortestPath(nodes, edges, h.nodeId, z.nodeId, 'truck_4x4');
        if (r4x4.timeSec < best4x4) {
          best4x4 = r4x4.timeSec;
          best4x4Edges = r4x4.pathEdges;
        }

        const rBoat = shortestPath(nodes, edges, h.nodeId, z.nodeId, 'boat');
        if (rBoat.timeSec < bestBoat) bestBoat = rBoat.timeSec;
      }

      for (const pe of best4x4Edges) {
        edgeUsageCount.set(pe.id, (edgeUsageCount.get(pe.id) || 0) + z.population);
      }

      const groundIsolated = !Number.isFinite(bestAmbulance) && !Number.isFinite(best4x4);
      const bestSurfaceSec = Math.min(bestAmbulance, best4x4, bestBoat);
      zoneMetrics.push({
        zoneId: z.id,
        name: z.name,
        nodeId: z.nodeId,
        population: z.population,
        preTimeMin: Number.isFinite(bestPre) ? Number((bestPre / 60).toFixed(1)) : null,
        ambulanceMin: Number.isFinite(bestAmbulance) ? Number((bestAmbulance / 60).toFixed(1)) : null,
        truck4x4Min: Number.isFinite(best4x4) ? Number((best4x4 / 60).toFixed(1)) : null,
        boatMin: Number.isFinite(bestBoat) ? Number((bestBoat / 60).toFixed(1)) : null,
        groundIsolated,
        delayMin: (Number.isFinite(bestSurfaceSec) && Number.isFinite(bestPre))
          ? Number(((bestSurfaceSec - bestPre) / 60).toFixed(1))
          : 999
      });
    }

    // Bottleneck scoring: test removal impact on active edges
    const bottlenecks = [];
    for (const [edgeId, popWeight] of edgeUsageCount.entries()) {
      const edge = edges.find(e => e.id === edgeId);
      if (!edge) continue;
      let impactedPop = 0;
      for (const z of zones) {
        const normal = hospitals.some(h => shortestPath(nodes, edges, h.nodeId, z.nodeId, 'truck_4x4').reachable);
        const without = hospitals.some(h => shortestPath(nodes, edges, h.nodeId, z.nodeId, 'truck_4x4', edgeId).reachable);
        if (normal && !without) impactedPop += z.population;
      }
      if (impactedPop > 0 || edge.isBridge || edge.damageState === 'minor_partial') {
        bottlenecks.push({
          edgeId: edge.id,
          name: edge.name,
          isBridge: !!edge.isBridge,
          damageState: edge.damageState,
          dependentPop: popWeight,
          cutIsolationPop: impactedPop,
          criticality: impactedPop > 0 ? 'CRITICAL_ARTICULATION' : 'HIGH_CONGESTION'
        });
      }
    }
    bottlenecks.sort((a, b) => (b.cutIsolationPop - a.cutIsolationPop) || (b.dependentPop - a.dependentPop));

    const isolatedPopulation = zoneMetrics.filter(z => z.groundIsolated).reduce((s, z) => s + z.population, 0);
    return { zoneMetrics, bottlenecks, isolatedPopulation };
  }

  global.GeoRouting = {
    MODALITY_SPECS,
    computeEdgeCostSec,
    updateGraphWithHazards,
    shortestPath,
    analyzeAccessibilityAndBottlenecks
  };
})(window);
