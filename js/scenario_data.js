/**
 * Adyar Basin / Saidapet Flood & Structural Collapse Scenario (ISRO DMSP Aligned)
 * Origin: 13.0180 N, 80.2250 E | EGM2008 Geoid Undulation: -91.2 m
 */
(function (global) {
  'use strict';

  const ORIGIN_LAT = 13.0180;
  const ORIGIN_LON = 80.2250;
  const frame = new global.GeoRef.GeoReferenceFrame(ORIGIN_LAT, ORIGIN_LON, -91.2);

  // Camera Intrinsics (Sony IMX477 / EO Gimbal 1920x1080, 24mm eq.)
  const CAMERA_K = {
    fx: 1380.0,
    fy: 1380.0,
    cx: 960.0,
    cy: 540.0,
    imgW: 1920,
    imgH: 1080
  };
  const CAMERA_DIST = {
    k1: -0.068,
    k2: 0.019,
    k3: -0.002,
    p1: 0.0004,
    p2: -0.0003
  };

  // Build 10m-resolution DEM grid covering [-900, +900] E x [-750, +750] N
  function createScenarioDEM() {
    const cellSize = 10;
    const minE = -950, minN = -800;
    const cols = 191, rows = 161;
    const heights = new Float32Array(cols * rows);

    for (let r = 0; r < rows; r++) {
      const N = minN + r * cellSize;
      for (let c = 0; c < cols; c++) {
        const E = minE + c * cellSize;
        // River channel runs roughly diagonally WSW -> ENE around N = 0.12*E - 30
        const riverCenterN = 0.12 * E - 30;
        const distRiver = Math.abs(N - riverCenterN);

        // Low floodplain near river (4.4m), rising to urban terraces (9-15m) + mild ridge north
        let h = 4.4 + 7.2 * (1 - Math.exp(-(distRiver * distRiver) / (220 * 220)));
        h += 0.9 * Math.sin(E / 240) * Math.cos(N / 210);
        if (N > 280) h += 2.2 * ((N - 280) / 400);
        heights[r * cols + c] = h;
      }
    }
    return new global.GeoRef.DEMSurface(minE, minN, cellSize, cols, rows, heights);
  }

  const DEM = createScenarioDEM();

  function enuNode(id, name, E, N, extra = {}) {
    const U = DEM.sample(E, N);
    const wgs = frame.enuToLatLonAlt(E, N, U);
    return { id, name, enu: [E, N, U], lat: wgs.lat, lon: wgs.lon, altMSL: Number(U.toFixed(2)), ...extra };
  }

  // Road & River Channel Network Nodes
  const NODES = [
    enuNode('N_HOSP1', 'Saidapet Trauma Hospital', -580, 390, { kind: 'hospital' }),
    enuNode('N_HOSP2', 'Guindy General Hospital', 560, 420, { kind: 'hospital' }),
    enuNode('N_DEPOT', 'NDRF Forward Staging Depot', -620, -390, { kind: 'depot' }),
    enuNode('N_SHELT1', 'Anna Relief Shelter', 540, -340, { kind: 'shelter' }),
    enuNode('N_PWR', 'Guindy 110kV Substation', 320, 260, { kind: 'power' }),
    enuNode('N_WTR', 'Adyar Water Pumping Node', -220, -240, { kind: 'water' }),

    enuNode('N1', 'Mount Rd North Jct', -320, 360),
    enuNode('N2', 'Maraimalai Bridge North', -40, 210),
    enuNode('N3', 'Kotturpuram Arterial', 290, 220),
    enuNode('N4', 'Maraimalai Bridge South', -20, -140),
    enuNode('N5', 'Saidapet East Market', 260, -160),
    enuNode('N6', 'Jafferkhanpet West', -380, -170),
    enuNode('N7', 'Little Mount Crossing', -120, 60),
    enuNode('N8', 'Riverbank Colony', 180, -35),
    enuNode('N9', 'Surya Nagar Block', 410, -110),
    enuNode('N10', 'Industrial Estate South', -260, -380),

    // River channel navigation waypoints (Boat only)
    enuNode('W1', 'Adyar Channel West', -600, -102),
    enuNode('W2', 'Adyar Channel Central', -30, -34),
    enuNode('W3', 'Adyar Channel East', 520, 32)
  ];

  const nodeMap = new Map(NODES.map(n => [n.id, n]));
  function makeEdge(id, from, to, name, baseSpeedMps, opts = {}) {
    const u = nodeMap.get(from), v = nodeMap.get(to);
    const len = Math.hypot(u.enu[0] - v.enu[0], u.enu[1] - v.enu[1]);
    return {
      id, from, to, name,
      lengthM: Number(len.toFixed(1)),
      baseSpeedMps,
      isBridge: !!opts.isBridge,
      isWaterChannel: !!opts.isWaterChannel,
      baselineFloodM: opts.baselineFloodM || 0
    };
  }

  const EDGES = [
    makeEdge('E_H1_N1', 'N_HOSP1', 'N1', 'Hospital Approach North', 12.5),
    makeEdge('E_N1_N2', 'N1', 'N2', 'Anna Salai Corridor W', 13.8),
    makeEdge('E_N2_N3', 'N2', 'N3', 'Sardar Patel Link', 12.5),
    makeEdge('E_N3_H2', 'N3', 'N_HOSP2', 'Guindy Hospital Way', 13.0),
    makeEdge('E_N3_PWR', 'N3', 'N_PWR', 'Substation Service Rd', 10.0),

    // Bridges crossing Adyar River
    makeEdge('E_BR_MAIN', 'N2', 'N4', 'Maraimalai Adyar Bridge', 12.0, { isBridge: true }),
    makeEdge('E_BR_WEST', 'N1', 'N7', 'Little Mount North Ramp', 11.0),
    makeEdge('E_N7_N6', 'N7', 'N6', 'Jafferkhanpet Causeway', 10.5, { isBridge: true }),
    makeEdge('E_N3_N8', 'N3', 'N8', 'Kotturpuram River Bridge', 11.5, { isBridge: true }),

    // South bank network
    makeEdge('E_DEP_N6', 'N_DEPOT', 'N6', 'Depot Bypass West', 12.0),
    makeEdge('E_DEP_N10', 'N_DEPOT', 'N10', 'South Ring Road', 12.5),
    makeEdge('E_N6_N4', 'N6', 'N4', 'Saidapet West Street', 9.5),
    makeEdge('E_N4_N5', 'N4', 'N5', 'Bazaar Main Road', 9.0),
    makeEdge('E_N5_N9', 'N5', 'N9', 'Surya Nagar Ave', 9.5),
    makeEdge('E_N8_N5', 'N8', 'N5', 'Riverbank Access', 8.5),
    makeEdge('E_N8_N9', 'N8', 'N9', 'East Embankment Rd', 9.0),
    makeEdge('E_N9_SH1', 'N9', 'N_SHELT1', 'Shelter Link Road', 10.5),
    makeEdge('E_N5_SH1', 'N5', 'N_SHELT1', 'South Shelter Arterial', 11.0),
    makeEdge('E_N10_WTR', 'N10', 'N_WTR', 'Pumping Station Spur', 9.5),
    makeEdge('E_WTR_N4', 'N_WTR', 'N4', 'Waterworks North Rd', 9.0),

    // Navigable river channel edges for rescue boats
    makeEdge('E_RIV_1', 'W1', 'W2', 'Adyar River Channel W', 6.0, { isWaterChannel: true, baselineFloodM: 2.5 }),
    makeEdge('E_RIV_2', 'W2', 'W3', 'Adyar River Channel E', 6.0, { isWaterChannel: true, baselineFloodM: 2.5 }),
    makeEdge('E_RIV_N7', 'W2', 'N7', 'Channel Access Ramp N7', 5.0, { isWaterChannel: true, baselineFloodM: 1.1 }),
    makeEdge('E_RIV_N8', 'W2', 'N8', 'Channel Access Bank N8', 5.0, { isWaterChannel: true, baselineFloodM: 1.2 }),
    makeEdge('E_RIV_N6', 'W1', 'N6', 'Flooded West Slipway', 5.0, { isWaterChannel: true, baselineFloodM: 1.0 })
  ];

  const CRITICAL_FACILITIES = [
    { id: 'FAC_HOSP1', name: 'Saidapet Trauma Hospital', type: 'hospital', nodeId: 'N_HOSP1', capacityBeds: 42, powerStatus: 'BACKUP_GEN', lat: nodeMap.get('N_HOSP1').lat, lon: nodeMap.get('N_HOSP1').lon },
    { id: 'FAC_HOSP2', name: 'Guindy General Hospital', type: 'hospital', nodeId: 'N_HOSP2', capacityBeds: 85, powerStatus: 'GRID_OK', lat: nodeMap.get('N_HOSP2').lat, lon: nodeMap.get('N_HOSP2').lon },
    { id: 'FAC_SHELT1', name: 'Anna Relief Shelter', type: 'shelter', nodeId: 'N_SHELT1', capacityBeds: 400, powerStatus: 'GRID_OK', lat: nodeMap.get('N_SHELT1').lat, lon: nodeMap.get('N_SHELT1').lon },
    { id: 'FAC_PWR1', name: 'Guindy 110kV Substation', type: 'power', nodeId: 'N_PWR', capacityBeds: 0, powerStatus: 'RISK_FLOOD_PERIMETER', lat: nodeMap.get('N_PWR').lat, lon: nodeMap.get('N_PWR').lon },
    { id: 'FAC_WTR1', name: 'Adyar Water Pumping Node', type: 'water', nodeId: 'N_WTR', capacityBeds: 0, powerStatus: 'DEGRADED', lat: nodeMap.get('N_WTR').lat, lon: nodeMap.get('N_WTR').lon }
  ];

  const POPULATION_ZONES = [
    { id: 'Z_N7', name: 'Little Mount Lowlands', nodeId: 'N7', population: 1420, vulnerabilityIdx: 0.88, enu: nodeMap.get('N7').enu },
    { id: 'Z_N8', name: 'Riverbank Colony', nodeId: 'N8', population: 1950, vulnerabilityIdx: 0.92, enu: nodeMap.get('N8').enu },
    { id: 'Z_N4', name: 'Saidapet Central', nodeId: 'N4', population: 2600, vulnerabilityIdx: 0.74, enu: nodeMap.get('N4').enu },
    { id: 'Z_N6', name: 'Jafferkhanpet South', nodeId: 'N6', population: 1850, vulnerabilityIdx: 0.78, enu: nodeMap.get('N6').enu },
    { id: 'Z_N9', name: 'Surya Nagar East', nodeId: 'N9', population: 1200, vulnerabilityIdx: 0.61, enu: nodeMap.get('N9').enu }
  ];

  const RESPONSE_RESOURCES = [
    { id: 'NDRF-BOAT-01', name: 'NDRF Inflatable Boat #1', modality: 'boat', nodeId: 'W1', capacityPersons: 12, equipment: 'Swift-water kit + AED', fuelPct: 92 },
    { id: 'NDRF-BOAT-02', name: 'NDRF Amphibious Craft #2', modality: 'boat', nodeId: 'N_DEPOT', capacityPersons: 16, equipment: 'De-watering pump + medical', fuelPct: 86 },
    { id: 'SAR-4X4-02', name: 'SDRF 4x4 Unimog Rescue', modality: 'truck_4x4', nodeId: 'N_DEPOT', capacityPersons: 10, equipment: 'Hydraulic cutter + debris winch', fuelPct: 88 },
    { id: 'AMB-04', name: '108 Trauma Ambulance #04', modality: 'ambulance', nodeId: 'N_HOSP1', capacityPersons: 2, equipment: 'ALS ICU', fuelPct: 95 },
    { id: 'AMB-09', name: '108 Trauma Ambulance #09', modality: 'ambulance', nodeId: 'N_HOSP2', capacityPersons: 2, equipment: 'ALS ICU', fuelPct: 91 },
    { id: 'IAF-HELI-01', name: 'Garud SAR Helicopter #01', modality: 'helicopter', nodeId: 'N_HOSP2', capacityPersons: 8, equipment: 'Hoist + trauma medevac', fuelPct: 74 }
  ];

  // Ground-Truth Physical World Entities visible along UAV trajectory & Satellite pass
  function worldEntity(id, cls, damageState, E, N, dims, opts = {}) {
    const U = DEM.sample(E, N);
    const wgs = frame.enuToLatLonAlt(E, N, U);
    return {
      id,
      object_class: cls,
      damage_state: damageState,
      gtENU: [E, N, U],
      gtLat: wgs.lat,
      gtLon: wgs.lon,
      gtAltMSL: Number(U.toFixed(2)),
      dims, // { w, l, h } meters
      heatK: opts.heatK || 299.0,
      radiusM: opts.radiusM || 35,
      waterDepthM: opts.waterDepthM || 0,
      moving: opts.moving || null,
      note: opts.note || ''
    };
  }

  const WORLD_ENTITIES = [
    // Trapped people on flooded roofs / embankments (warm thermal signature 309K)
    worldEntity('GT-PER-01', 'person', 'inundated', -112, 54, { w: 0.9, l: 0.9, h: 1.7 }, { heatK: 309.8, moving: { vx: 0.25, vy: 0.1 }, note: 'Stranded person waving on Little Mount terrace' }),
    worldEntity('GT-PER-02', 'person', 'inundated', -106, 59, { w: 0.9, l: 0.9, h: 1.7 }, { heatK: 309.4, moving: { vx: -0.15, vy: 0.12 }, note: 'Child + adult near flooded parapet' }),
    worldEntity('GT-PER-03', 'person', 'major_collapsed', 165, -28, { w: 0.9, l: 0.9, h: 1.6 }, { heatK: 310.2, note: 'Person trapped beside collapsed masonry at Riverbank Colony' }),
    worldEntity('GT-PER-04', 'person', 'inundated', 186, -42, { w: 0.9, l: 0.9, h: 1.7 }, { heatK: 309.5, note: 'Person on submerged vehicle roof' }),
    worldEntity('GT-PER-05', 'person', 'intact', -30, 198, { w: 0.8, l: 0.8, h: 1.7 }, { heatK: 308.9, note: 'Civilian near bridge barricade' }),

    // Vehicles
    worldEntity('GT-VEH-01', 'vehicle', 'inundated', -132, 42, { w: 2.2, l: 4.5, h: 1.6 }, { heatK: 303.2, note: 'Submerged sedan blocking Little Mount ramp' }),
    worldEntity('GT-VEH-02', 'vehicle', 'minor_partial', -22, -118, { w: 2.5, l: 5.8, h: 2.3 }, { heatK: 305.5, moving: { vx: 0.6, vy: 0.0 }, note: 'Stranded utility truck south of Maraimalai Bridge' }),
    worldEntity('GT-VEH-03', 'vehicle', 'intact', -245, 310, { w: 2.3, l: 5.2, h: 2.4 }, { heatK: 307.1, moving: { vx: 2.2, vy: -0.8 }, note: 'Moving emergency patrol vehicle on Anna Salai' }),

    // Buildings
    worldEntity('GT-BLD-01', 'building', 'major_collapsed', 162, -24, { w: 16, l: 14, h: 6.5 }, { heatK: 304.5, note: '2-storey residential collapse in Riverbank Colony' }),
    worldEntity('GT-BLD-02', 'building', 'inundated', -108, 66, { w: 14, l: 12, h: 7.0 }, { heatK: 301.2, note: 'Flooded clinic annex with rooftop survivors' }),
    worldEntity('GT-BLD-03', 'building', 'minor_partial', 255, -155, { w: 18, l: 15, h: 8.5 }, { heatK: 301.0, note: 'Roof sheet damage at Saidapet market hall' }),
    worldEntity('GT-BLD-04', 'building', 'intact', 315, 255, { w: 22, l: 18, h: 7.5 }, { heatK: 308.0, note: 'Guindy Substation transformer bay (warm operational)' }),

    // Damaged Roads & Debris Fields & Flooded Zones
    worldEntity('GT-RD-01', 'road_segment', 'major_collapsed', -30, 35, { w: 14, l: 28, h: 1.5 }, { heatK: 298.5, radiusM: 42, note: 'Maraimalai Adyar Bridge approach deck failure' }),
    worldEntity('GT-DEB-01', 'debris_field', 'major_collapsed', -205, -155, { w: 18, l: 16, h: 2.4 }, { heatK: 299.5, radiusM: 45, note: 'Uprooted trees & masonry blocking Saidapet West St' }),
    worldEntity('GT-DEB-02', 'debris_field', 'minor_partial', 105, -148, { w: 12, l: 10, h: 1.2 }, { heatK: 299.2, radiusM: 32, note: 'Partial lane debris on Bazaar Main Rd (passable by 4x4)' }),
    worldEntity('GT-FLD-01', 'flooded_zone', 'inundated', -115, 48, { w: 150, l: 120, h: 0.2 }, { heatK: 295.0, radiusM: 105, waterDepthM: 1.35, note: 'Deep Adyar overflow at Little Mount' }),
    worldEntity('GT-FLD-02', 'flooded_zone', 'inundated', 180, -35, { w: 165, l: 130, h: 0.2 }, { heatK: 295.2, radiusM: 115, waterDepthM: 1.15, note: 'Riverbank Colony surge inundation' }),
    worldEntity('GT-FLD-03', 'flooded_zone', 'inundated', 290, 95, { w: 140, l: 100, h: 0.2 }, { heatK: 295.1, radiusM: 95, waterDepthM: 0.85, note: 'Kotturpuram Bridge south inundation' })
  ];

  // Satellite Multi-Temporal Detections (EOS-04 SAR + Cartosat-3 + HySIS)
  const SATELLITE_DETECTIONS = [
    {
      detection_id: 'det-sat01-20261201T031500Z-00087',
      timestamp: '2026-12-01T03:15:00.000Z',
      source_type: 'satellite',
      sensor: 'Cartosat-3 + EOS-04 SAR',
      object_class: 'road_segment',
      damage_state: 'major_collapsed',
      confidence: 0.88,
      bbox_xyxy: [910.0, 512.0, 978.0, 560.0],
      latitude: WORLD_ENTITIES.find(w => w.id === 'GT-RD-01').gtLat + 0.00003,
      longitude: WORLD_ENTITIES.find(w => w.id === 'GT-RD-01').gtLon - 0.00002,
      altitude_m: WORLD_ENTITIES.find(w => w.id === 'GT-RD-01').gtAltMSL,
      estimated_pos_error_m: 6.2,
      priority_score: 0,
      radiusM: 42,
      evidence_lineage: ['eos04-sar-coh-drop-0.71-to-0.18', 'cartosat3-bitemporal-diff']
    },
    {
      detection_id: 'det-sat02-20261201T031800Z-00104',
      timestamp: '2026-12-01T03:18:00.000Z',
      source_type: 'satellite',
      sensor: 'EOS-04 SAR + HySIS MNDWI',
      object_class: 'flooded_zone',
      damage_state: 'inundated',
      confidence: 0.93,
      bbox_xyxy: [520.0, 410.0, 740.0, 610.0],
      latitude: WORLD_ENTITIES.find(w => w.id === 'GT-FLD-01').gtLat,
      longitude: WORLD_ENTITIES.find(w => w.id === 'GT-FLD-01').gtLon,
      altitude_m: WORLD_ENTITIES.find(w => w.id === 'GT-FLD-01').gtAltMSL,
      estimated_pos_error_m: 7.4,
      priority_score: 0,
      radiusM: 105,
      waterDepthM: 1.35,
      evidence_lineage: ['eos04-sar-vv-drop-11dB', 'hysis-mndwi-0.68']
    },
    {
      detection_id: 'det-sat03-20261201T031800Z-00109',
      timestamp: '2026-12-01T03:18:00.000Z',
      source_type: 'satellite',
      sensor: 'EOS-04 SAR',
      object_class: 'flooded_zone',
      damage_state: 'inundated',
      confidence: 0.90,
      bbox_xyxy: [1120.0, 560.0, 1340.0, 740.0],
      latitude: WORLD_ENTITIES.find(w => w.id === 'GT-FLD-02').gtLat,
      longitude: WORLD_ENTITIES.find(w => w.id === 'GT-FLD-02').gtLon,
      altitude_m: WORLD_ENTITIES.find(w => w.id === 'GT-FLD-02').gtAltMSL,
      estimated_pos_error_m: 7.1,
      priority_score: 0,
      radiusM: 115,
      waterDepthM: 1.15,
      evidence_lineage: ['eos04-sar-vv-drop-9.8dB']
    },
    {
      detection_id: 'det-sat04-20261201T031800Z-00112',
      timestamp: '2026-12-01T03:18:00.000Z',
      source_type: 'satellite',
      sensor: 'EOS-04 SAR + Cartosat-3',
      object_class: 'flooded_zone',
      damage_state: 'inundated',
      confidence: 0.87,
      bbox_xyxy: [1280.0, 380.0, 1450.0, 510.0],
      latitude: WORLD_ENTITIES.find(w => w.id === 'GT-FLD-03').gtLat,
      longitude: WORLD_ENTITIES.find(w => w.id === 'GT-FLD-03').gtLon,
      altitude_m: WORLD_ENTITIES.find(w => w.id === 'GT-FLD-03').gtAltMSL,
      estimated_pos_error_m: 7.8,
      priority_score: 0,
      radiusM: 95,
      waterDepthM: 0.85,
      evidence_lineage: ['eos04-sar-vh-specular', 'cartosat3-turbidity-plume']
    },
    {
      detection_id: 'det-sat05-20261201T031500Z-00118',
      timestamp: '2026-12-01T03:15:00.000Z',
      source_type: 'satellite',
      sensor: 'Cartosat-3 Optical',
      object_class: 'debris_field',
      damage_state: 'major_collapsed',
      confidence: 0.82,
      bbox_xyxy: [410.0, 710.0, 490.0, 775.0],
      latitude: WORLD_ENTITIES.find(w => w.id === 'GT-DEB-01').gtLat + 0.00004,
      longitude: WORLD_ENTITIES.find(w => w.id === 'GT-DEB-01').gtLon + 0.00003,
      altitude_m: WORLD_ENTITIES.find(w => w.id === 'GT-DEB-01').gtAltMSL,
      estimated_pos_error_m: 6.5,
      priority_score: 0,
      radiusM: 45,
      evidence_lineage: ['cartosat3-texture-anomaly']
    },
    {
      detection_id: 'det-sat06-20261201T031800Z-00125',
      timestamp: '2026-12-01T03:18:00.000Z',
      source_type: 'satellite',
      sensor: 'EOS-04 SAR (Urban Layover)',
      object_class: 'road_segment',
      damage_state: 'inundated',
      confidence: 0.56,
      bbox_xyxy: [1310.0, 620.0, 1380.0, 675.0],
      latitude: nodeMap.get('N5').lat,
      longitude: nodeMap.get('N5').lon,
      altitude_m: nodeMap.get('N5').altMSL,
      estimated_pos_error_m: 8.9,
      priority_score: 0,
      radiusM: 35,
      waterDepthM: 0.65,
      evidence_lineage: ['eos04-sar-ambiguous-corner-reflector'],
      conflictCandidate: true
    }
  ];

  // UAV Trajectory generator: loops smoothly over Little Mount -> Maraimalai Bridge -> Riverbank Colony
  function getUAVTelemetryAt(missionSec, mitigatedMode = true) {
    const period = 24.0;
    const phase = (missionSec % period) / period; // 0..1
    const theta = phase * Math.PI * 2;

    // Elliptical sweep covering Little Mount (-120, 60), Bridge (-30, 35), Riverbank (180, -35)
    const E = 25 + 175 * Math.cos(theta);
    const N = 15 + 65 * Math.sin(theta) - 0.15 * E;
    const agl = 105 + 8 * Math.sin(theta * 2);
    const groundZ = DEM.sample(E, N);
    const altMSL = groundZ + agl;

    // Tangent heading
    const dE = -175 * Math.sin(theta);
    const dN = 65 * Math.cos(theta) - 0.15 * dE;
    const headingDeg = (Math.atan2(dE, dN) * 180) / Math.PI;

    const wgs = frame.enuToLatLonAlt(E, N, altMSL);

    // Unmitigated mode injects realistic raw GNSS drift + 1.6 deg gimbal bias + 4.5m DEM bias
    const driftE = mitigatedMode ? 0.65 * Math.sin(missionSec * 0.7) : 4.2 + 2.8 * Math.sin(missionSec * 0.5);
    const driftN = mitigatedMode ? 0.55 * Math.cos(missionSec * 0.6) : -3.8 + 2.5 * Math.cos(missionSec * 0.4);
    const measWgs = frame.enuToLatLonAlt(E + driftE, N + driftN, altMSL + (mitigatedMode ? 0.6 : 4.5));

    const gimbalPitch = -62 + 6 * Math.cos(theta);
    const gimbalBias = mitigatedMode ? 0.12 : 1.75;

    return {
      missionSec,
      trueENU: [E, N, altMSL],
      truePose: {
        lat: wgs.lat,
        lon: wgs.lon,
        altMSL,
        yawDeg: headingDeg,
        pitchDeg: 2.0,
        rollDeg: 3.5 * Math.sin(theta),
        gimbalYawDeg: 0,
        gimbalPitchDeg: gimbalPitch,
        gimbalRollDeg: 0
      },
      measuredTelemetry: {
        lat: measWgs.lat,
        lon: measWgs.lon,
        altMSL: measWgs.altMSL,
        aglM: agl,
        yawDeg: headingDeg + (mitigatedMode ? 0.15 : 1.4),
        pitchDeg: 2.0 + (mitigatedMode ? 0.08 : 0.9),
        rollDeg: 3.5 * Math.sin(theta),
        gimbalYawDeg: mitigatedMode ? 0.1 : 1.3,
        gimbalPitchDeg: gimbalPitch + gimbalBias,
        gimbalRollDeg: mitigatedMode ? -0.08 : -1.1,
        yawRateDegS: 4.5,
        pitchRateDegS: 1.2,
        rollRateDegS: 2.0,
        rollingShutterS: 0.015,
        fixType: mitigatedMode ? 'RTK + VIS-ORTHO' : 'SINGLE-GNSS (RAW)'
      }
    };
  }

  global.ScenarioData = {
    ORIGIN_LAT,
    ORIGIN_LON,
    frame,
    DEM,
    CAMERA_K,
    CAMERA_DIST,
    NODES,
    EDGES,
    CRITICAL_FACILITIES,
    POPULATION_ZONES,
    RESPONSE_RESOURCES,
    WORLD_ENTITIES,
    SATELLITE_DETECTIONS,
    getUAVTelemetryAt
  };
})(window);
