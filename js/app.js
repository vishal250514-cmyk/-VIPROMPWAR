/**
 * Main Application Controller:
 * Connects UAV Vision Simulator, Geospatial Map Renderer, Multi-Agent Pipeline,
 * MPE Evaluator, Edge GPU Profiler, and GeoJSON/CSV/WebM Exports.
 */
(function (global) {
  'use strict';

  const scenario = global.ScenarioData;
  const uavCanvas = document.getElementById('uavCanvas');
  const mapCanvas = document.getElementById('mapCanvas');
  const mapCtx = mapCanvas.getContext('2d');
  const vision = new global.VisionSim.UAVVisionEngine(uavCanvas, scenario);

  let isPlaying = true;
  let missionSec = 2.0;
  let injectFault = false;
  let selectedDetId = null;
  let latestAgentOutput = null;
  let latestUavResult = null;
  let latestMpeReport = null;
  let mediaRecorder = null;
  let recordedChunks = [];

  // Map coordinate transform: ENU [-750..+750] x [-520..+520] -> canvas
  function enuToMapXY(E, N) {
    const W = mapCanvas.width, H = mapCanvas.height;
    const x = ((E + 740) / 1480) * W;
    const y = H - ((N + 500) / 1000) * H;
    return [x, y];
  }

  function renderMap(agentOut, uavTelem) {
    const ctx = mapCtx;
    const W = mapCanvas.width, H = mapCanvas.height;
    const layer = document.getElementById('satLayer').value;
    const modality = document.getElementById('routeModality').value;

    ctx.clearRect(0, 0, W, H);

    // 1. Satellite Layer Background Simulation (Pre-Opt, Post-Opt, EOS-04 SAR, HySIS)
    if (layer === 'sar') {
      ctx.fillStyle = '#0a0f1a';
    } else if (layer === 'hysis') {
      ctx.fillStyle = '#0f1b1a';
    } else if (layer === 'pre_opt') {
      ctx.fillStyle = '#15221a';
    } else {
      ctx.fillStyle = '#121b22';
    }
    ctx.fillRect(0, 0, W, H);

    // Subtle UTM grid lines
    ctx.strokeStyle = 'rgba(148,163,184,0.09)';
    ctx.lineWidth = 1;
    for (let E = -600; E <= 600; E += 200) {
      const [x] = enuToMapXY(E, 0);
      ctx.beginPath(); ctx.moveTo(x, 0); ctx.lineTo(x, H); ctx.stroke();
    }
    for (let N = -400; N <= 400; N += 200) {
      const [, y] = enuToMapXY(0, N);
      ctx.beginPath(); ctx.moveTo(0, y); ctx.lineTo(W, y); ctx.stroke();
    }

    // River channel polygon
    ctx.beginPath();
    [[-740, -170], [740, 10], [740, 105], [-740, -70]].forEach(([E, N], idx) => {
      const [x, y] = enuToMapXY(E, N);
      if (idx === 0) ctx.moveTo(x, y); else ctx.lineTo(x, y);
    });
    ctx.closePath();
    ctx.fillStyle = layer === 'sar' ? 'rgba(2, 6, 23, 0.85)' : layer === 'hysis' ? 'rgba(6, 182, 212, 0.45)' : 'rgba(14, 116, 144, 0.45)';
    ctx.fill();

    // Flooded zones from fused detections (skip if pre_opt)
    if (layer !== 'pre_opt') {
      for (const d of agentOut.fusedDetections) {
        if (d.object_class !== 'flooded_zone') continue;
        const enu = scenario.frame.latLonAltToENU(d.latitude, d.longitude, d.altitude_m);
        const [cx, cy] = enuToMapXY(enu[0], enu[1]);
        const rPx = ((d.radiusM || 95) / 1480) * W;
        ctx.fillStyle = layer === 'sar'
          ? 'rgba(56, 189, 248, 0.34)'
          : layer === 'hysis'
            ? 'rgba(20, 184, 166, 0.38)'
            : 'rgba(6, 182, 212, 0.25)';
        ctx.beginPath();
        ctx.arc(cx, cy, rPx, 0, Math.PI * 2);
        ctx.fill();
        ctx.strokeStyle = 'rgba(34, 211, 238, 0.7)';
        ctx.lineWidth = 1.5;
        ctx.stroke();
      }
    }

    // 2. Road Network Edges colored by passability
    const nodeMap = new Map(agentOut.graphState.nodes.map(n => [n.id, n]));
    for (const edge of agentOut.graphState.edges) {
      const u = nodeMap.get(edge.from), v = nodeMap.get(edge.to);
      const [x1, y1] = enuToMapXY(u.enu[0], u.enu[1]);
      const [x2, y2] = enuToMapXY(v.enu[0], v.enu[1]);

      if (edge.isWaterChannel) {
        ctx.setLineDash([5, 5]);
        ctx.strokeStyle = modality === 'boat' ? '#38bdf8' : 'rgba(56,189,248,0.25)';
        ctx.lineWidth = modality === 'boat' ? 2.5 : 1.2;
      } else {
        ctx.setLineDash([]);
        const cost = global.GeoRouting.computeEdgeCostSec(edge, modality);
        if (!Number.isFinite(cost)) {
          ctx.strokeStyle = '#ef4444';
          ctx.lineWidth = 3.5;
        } else if (edge.damageState === 'minor_partial' || edge.damageState === 'inundated') {
          ctx.strokeStyle = '#f59e0b';
          ctx.lineWidth = 3.2;
        } else {
          ctx.strokeStyle = '#22c55e';
          ctx.lineWidth = 2.6;
        }
      }
      ctx.beginPath();
      ctx.moveTo(x1, y1);
      ctx.lineTo(x2, y2);
      ctx.stroke();
      ctx.setLineDash([]);
    }

    // 3. Verified Dispatch Routes (white animated dashed lines)
    for (const rec of agentOut.recommendations) {
      if (!rec.route?.pathNodes?.length) continue;
      ctx.save();
      ctx.strokeStyle = rec.verificationStatus === 'VERIFIED' ? '#ffffff' : '#fcd34d';
      ctx.lineWidth = 3.5;
      ctx.setLineDash([8, 6]);
      ctx.lineDashOffset = -(missionSec * 18) % 28;
      ctx.beginPath();
      rec.route.pathNodes.forEach((nid, idx) => {
        const n = nodeMap.get(nid);
        const [x, y] = enuToMapXY(n.enu[0], n.enu[1]);
        if (idx === 0) ctx.moveTo(x, y); else ctx.lineTo(x, y);
      });
      ctx.stroke();
      ctx.restore();
    }

    // 4. Critical Facilities & Population Zones
    ctx.font = '600 10px Inter, sans-serif';
    for (const fac of scenario.CRITICAL_FACILITIES) {
      const n = nodeMap.get(fac.nodeId);
      const [x, y] = enuToMapXY(n.enu[0], n.enu[1]);
      ctx.fillStyle = fac.type === 'hospital' ? '#f43f5e' : fac.type === 'shelter' ? '#22c55e' : '#eab308';
      ctx.fillRect(x - 6, y - 6, 12, 12);
      ctx.strokeStyle = '#fff';
      ctx.lineWidth = 1.2;
      ctx.strokeRect(x - 6, y - 6, 12, 12);
      ctx.fillStyle = '#f8fafc';
      ctx.fillText(fac.name.split(' ')[0], x + 9, y + 3);
    }

    // 5. Georeferenced Detections + Positional Uncertainty Ellipses
    for (const d of agentOut.fusedDetections) {
      if (d.object_class === 'flooded_zone') continue;
      const enu = scenario.frame.latLonAltToENU(d.latitude, d.longitude, d.altitude_m);
      const [x, y] = enuToMapXY(enu[0], enu[1]);
      const errPx = Math.max(4, (d.estimated_pos_error_m / 1480) * W);
      const isSel = d.detection_id === selectedDetId;

      // Uncertainty circle
      ctx.beginPath();
      ctx.arc(x, y, errPx, 0, Math.PI * 2);
      ctx.fillStyle = isSel ? 'rgba(250, 204, 21, 0.25)' : 'rgba(56, 189, 248, 0.12)';
      ctx.fill();
      ctx.strokeStyle = isSel ? '#facc15' : 'rgba(125, 211, 252, 0.6)';
      ctx.lineWidth = isSel ? 2 : 1;
      ctx.stroke();

      // Core dot
      ctx.beginPath();
      ctx.arc(x, y, d.object_class === 'person' ? 4.5 : 3.5, 0, Math.PI * 2);
      ctx.fillStyle = global.VisionSim.CLASS_COLORS[d.object_class] || '#fff';
      ctx.fill();
    }

    // 6. Live UAV Position & Footprint Indicator
    const [ux, uy] = enuToMapXY(uavTelem.trueENU[0], uavTelem.trueENU[1]);
    ctx.save();
    ctx.translate(ux, uy);
    ctx.rotate((uavTelem.truePose.yawDeg * Math.PI) / 180);
    ctx.fillStyle = '#facc15';
    ctx.beginPath();
    ctx.moveTo(0, -9);
    ctx.lineTo(7, 7);
    ctx.lineTo(0, 3);
    ctx.lineTo(-7, 7);
    ctx.closePath();
    ctx.fill();
    ctx.restore();
    ctx.fillStyle = '#fef08a';
    ctx.fillText('UAV-03', ux + 10, uy - 6);
  }

  function updatePanels(agentOut, uavRes) {
    // 1. Evaluate MPE against ground-truth objects seen by UAV
    const gtRecords = uavRes.detections
      .filter(d => d.gtLat !== undefined && d.gtLon !== undefined)
      .map(d => ({
        id: d.gt_id || d.detection_id,
        object_class: d.object_class,
        predLat: d.latitude,
        predLon: d.longitude,
        gtLat: d.gtLat,
        gtLon: d.gtLon,
        estErr: d.estimated_pos_error_m,
        lookAngleDeg: d.lookAngleDeg
      }));

    if (gtRecords.length > 0) {
      latestMpeReport = global.GeoRef.evaluateMPE(gtRecords, scenario.frame);
      const mpeEl = document.getElementById('kpiMpe');
      mpeEl.textContent = `${latestMpeReport.mpeM} m`;
      mpeEl.className = `kpi-val ${latestMpeReport.targetMet ? 'kpi-ok' : 'kpi-bad'}`;
      document.getElementById('kpiCe95').textContent = `${latestMpeReport.ce95M} m`;

      const mpeBadge = document.getElementById('mpeStatusBadge');
      mpeBadge.textContent = latestMpeReport.targetMet ? 'PASS (<=10m)' : 'FAIL (>10m)';
      mpeBadge.className = `badge ${latestMpeReport.targetMet ? 'badge-green' : 'badge-red'}`;

      document.getElementById('mpeSummary').textContent =
        `N=${latestMpeReport.count} | MPE=${latestMpeReport.mpeM}m | RMSE=${latestMpeReport.rmseM}m | CE90=${latestMpeReport.ce90M}m | CE95=${latestMpeReport.ce95M}m`;

      const tbody = document.getElementById('mpeTableBody');
      tbody.innerHTML = latestMpeReport.samples.slice(0, 7).map((s, idx) => {
        const rec = gtRecords[idx];
        return `<tr>
          <td class="mono">${s.id}</td>
          <td>${s.className}</td>
          <td>${s.lookAngleDeg}°</td>
          <td class="mono">±${rec.estErr}m</td>
          <td class="mono" style="color:${s.err <= 10 ? '#86efac' : '#fca5a5'}">${s.err.toFixed(2)}m</td>
        </tr>`;
      }).join('');
    }

    // 2. KPI Strip & Edge GPU Telemetry
    document.getElementById('kpiIso').textContent = `${agentOut.accessReport.isolatedPopulation} ppl`;
    const prec = document.getElementById('edgePrecision').value;
    const skipN = Number(document.getElementById('edgeSkip').value);
    const tempC = Number(document.getElementById('edgeTemp').value);
    const baseMs = prec === 'FP16' ? 31.4 : prec === 'FP16+INT8' ? 14.8 : 11.2;
    const effSkip = tempC >= 80 ? Math.max(skipN, 10) : skipN;
    const avgMs = (baseMs + (effSkip - 1) * 1.4) / effSkip;
    const fps = Math.min(30, 1000 / avgMs).toFixed(1);
    const throttleState = tempC >= 83 ? 'CRITICAL (960p + Thermal Only)' : tempC >= 75 ? 'WARN (15W Stepdown)' : 'NOMINAL (25W)';

    document.getElementById('kpiFps').textContent = `${avgMs.toFixed(1)}ms (${fps} FPS)`;
    document.getElementById('edgeStatsText').textContent = `Avg: ${avgMs.toFixed(1)} ms | ${fps} FPS | ${throttleState}`;
    document.getElementById('edgePowerBadge').textContent = `${tempC >= 75 ? '15W' : '25W'} | ${prec}`;

    const fixBadge = document.getElementById('uavFixBadge');
    fixBadge.textContent = uavRes.telemetry.measuredTelemetry.fixType;
    fixBadge.className = `badge ${vision.options.mitigatedGeoref ? 'badge-green' : 'badge-red'}`;

    const supStep = agentOut.trace[agentOut.trace.length - 1];
    const supKpi = document.getElementById('kpiSup');
    supKpi.textContent = supStep.status === 'ALL_VERIFIED' ? 'VERIFIED' : 'REMEDIATED';
    supKpi.className = `kpi-val ${supStep.status === 'ALL_VERIFIED' ? 'kpi-ok' : 'kpi-warn'}`;

    // 3. Zone Accessibility Table
    document.getElementById('zoneTableBody').innerHTML = agentOut.rankedZones.map(z => `
      <tr>
        <td><strong>${z.name}</strong></td>
        <td>${z.population}</td>
        <td class="mono">${z.ambulanceMin !== null ? z.ambulanceMin + 'm' : '<span style="color:#ef4444">BLOCK</span>'}</td>
        <td class="mono">${z.truck4x4Min !== null ? z.truck4x4Min + 'm' : '<span style="color:#ef4444">BLOCK</span>'}</td>
        <td class="mono">${z.boatMin !== null ? z.boatMin + 'm' : '—'}</td>
        <td><span class="badge ${z.priority_score > 75 ? 'badge-red' : 'badge-amber'}">${z.priority_score}</span></td>
      </tr>
    `).join('');

    const topBn = agentOut.accessReport.bottlenecks[0];
    document.getElementById('bottleneckBanner').innerHTML = topBn
      ? `<strong>Bottleneck Alert:</strong> <code>${topBn.name}</code> (${topBn.criticality}) — failure isolates ${topBn.cutIsolationPop} residents; ${topBn.dependentPop} dependent.`
      : 'No single-edge articulation failure detected.';

    // 4. Agent Trace
    document.getElementById('agentTraceBox').innerHTML = agentOut.trace.map(t => {
      const cls = t.status.includes('OK') || t.status === 'ALL_VERIFIED' ? 'ok' : 'warn';
      const bCls = cls === 'ok' ? 'badge-green' : 'badge-amber';
      return `<div class="agent-step ${cls}">
        <div class="agent-title"><span>${t.agent}</span><span class="badge ${bCls}">${t.status}</span></div>
        <div style="color:#cbd5e1;font-size:11px;">${t.summary}</div>
      </div>`;
    }).join('');

    // 5. Explainable Recommendations
    document.getElementById('recCountBadge').textContent = `${agentOut.recommendations.length} PLANS`;
    document.getElementById('recommendationsBox').innerHTML = agentOut.recommendations.map(rec => {
      const bCls = rec.verificationStatus === 'VERIFIED' ? 'badge-green' : 'badge-amber';
      const evHtml = rec.evidenceIds.map(id => `<span class="ev-chip" data-detid="${id}">${id}</span>`).join('');
      return `<div class="rec-card">
        <div class="rec-head">
          <span>${rec.unit.id} &rarr; ${rec.targetZone}</span>
          <span class="badge ${bCls}">${rec.verificationStatus}</span>
        </div>
        <div class="rec-meta">
          Priority: <strong>${rec.priority_score}</strong> | ETA: <strong>${rec.etaMin} min</strong> | Conf: <strong>${rec.confidence}</strong> | Evac: ${rec.evacHospital}
        </div>
        <div style="font-size:11px;color:#94a3b8;margin-bottom:4px;"><strong>Trade-off:</strong> ${rec.tradeoffNote}</div>
        ${rec.criticNotes?.length ? `<div style="font-size:10px;color:#fcd34d;margin-bottom:4px;">Critic: ${rec.criticNotes.join(' | ')}</div>` : ''}
        <div>${evHtml}</div>
      </div>`;
    }).join('');

    document.querySelectorAll('.ev-chip').forEach(el => {
      el.addEventListener('click', () => { selectedDetId = el.dataset.detid; });
    });

    // 6. Detection Log Table
    document.getElementById('detCountBadge').textContent = `${agentOut.fusedDetections.length} RECORDS`;
    document.getElementById('detTableBody').innerHTML = agentOut.fusedDetections.slice(0, 14).map(d => `
      <tr style="cursor:pointer;${d.detection_id === selectedDetId ? 'background:rgba(56,189,248,0.18);' : ''}" onclick="window.__selectDet('${d.detection_id}')">
        <td class="mono">${d.detection_id.slice(-10)}</td>
        <td>${d.source_type}</td>
        <td>${d.object_class} <span style="color:#94a3b8">(${d.damage_state})</span></td>
        <td class="mono">${d.confidence}</td>
        <td class="mono">${d.latitude.toFixed(4)}, ${d.longitude.toFixed(4)}</td>
        <td class="mono">±${d.estimated_pos_error_m}m</td>
      </tr>
    `).join('');
  }

  global.__selectDet = (id) => { selectedDetId = id; };

  function stepSimulation(forceRun = false) {
    if (isPlaying || forceRun) {
      if (isPlaying) missionSec += 0.2;
      latestUavResult = vision.renderAndDetect(missionSec);
      latestAgentOutput = global.AgentOrchestrator.runMultiAgentPipeline(
        latestUavResult.detections, scenario, { injectFault }
      );
      renderMap(latestAgentOutput, latestUavResult.telemetry);
      updatePanels(latestAgentOutput, latestUavResult);
    }
  }

  // Export Helpers matching exact 12-field schema
  function toGeoJSON(detections) {
    return {
      type: 'FeatureCollection',
      crs_note: 'WGS84 (EPSG:4326) horizontal, EGM2008 orthometric height (EPSG:3855)',
      features: detections.map(d => ({
        type: 'Feature',
        geometry: {
          type: 'Point',
          coordinates: [d.longitude, d.latitude, d.altitude_m]
        },
        properties: {
          detection_id: d.detection_id,
          timestamp: d.timestamp,
          source_type: d.source_type,
          object_class: d.object_class,
          damage_state: d.damage_state,
          confidence: d.confidence,
          bbox_xyxy: d.bbox_xyxy,
          latitude: d.latitude,
          longitude: d.longitude,
          altitude_m: d.altitude_m,
          estimated_pos_error_m: d.estimated_pos_error_m,
          priority_score: d.priority_score
        }
      }))
    };
  }

  function toCSV(detections) {
    const header = 'detection_id,timestamp,source_type,object_class,damage_state,confidence,bbox_xyxy,latitude,longitude,altitude_m,estimated_pos_error_m,priority_score';
    const rows = detections.map(d => [
      d.detection_id,
      d.timestamp,
      d.source_type,
      d.object_class,
      d.damage_state,
      d.confidence,
      `"[${d.bbox_xyxy.join(',')}]"`,
      d.latitude,
      d.longitude,
      d.altitude_m,
      d.estimated_pos_error_m,
      d.priority_score
    ].join(','));
    return [header, ...rows].join('\n');
  }

  function downloadFile(filename, content, mime) {
    const blob = new Blob([content], { type: mime });
    const url = URL.createObjectURL(blob);
    const a = document.createElement('a');
    a.href = url; a.download = filename;
    document.body.appendChild(a); a.click(); a.remove();
    URL.revokeObjectURL(url);
  }

  // Wire Controls
  document.getElementById('btnPlayPause').addEventListener('click', (e) => {
    isPlaying = !isPlaying;
    e.target.textContent = isPlaying ? 'Pause Mission' : 'Resume Mission';
  });
  document.getElementById('uavSensor').addEventListener('change', (e) => {
    vision.options.sensorMode = e.target.value;
    stepSimulation(true);
  });
  document.getElementById('btnSmoke').addEventListener('click', (e) => {
    vision.options.smokeOcclusion = !vision.options.smokeOcclusion;
    e.target.textContent = `Smoke/Cloud: ${vision.options.smokeOcclusion ? 'ON' : 'OFF'}`;
    e.target.classList.toggle('active', vision.options.smokeOcclusion);
    stepSimulation(true);
  });
  document.getElementById('btnMitigated').addEventListener('click', (e) => {
    vision.options.mitigatedGeoref = !vision.options.mitigatedGeoref;
    e.target.textContent = vision.options.mitigatedGeoref ? 'Georef: Mitigated (<=10m)' : 'Georef: Uncalibrated (Raw)';
    e.target.classList.toggle('active', vision.options.mitigatedGeoref);
    e.target.classList.toggle('danger', !vision.options.mitigatedGeoref);
    stepSimulation(true);
  });
  document.getElementById('btnFaultTest').addEventListener('click', (e) => {
    injectFault = !injectFault;
    e.target.textContent = injectFault ? 'Fault Active (Critic Caught!)' : 'Inject Fault (Critic Test)';
    stepSimulation(true);
  });
  document.getElementById('satLayer').addEventListener('change', () => stepSimulation(true));
  document.getElementById('routeModality').addEventListener('change', () => stepSimulation(true));

  document.getElementById('edgePrecision').addEventListener('change', (e) => {
    vision.options.precisionMode = e.target.value;
    stepSimulation(true);
  });
  document.getElementById('edgeSkip').addEventListener('input', (e) => {
    vision.options.keyframeSkipN = Number(e.target.value);
    document.getElementById('lblSkipN').textContent = e.target.value;
    stepSimulation(true);
  });
  document.getElementById('edgeTemp').addEventListener('input', (e) => {
    vision.options.thermalTempC = Number(e.target.value);
    document.getElementById('lblTemp').textContent = `${e.target.value}°C`;
    stepSimulation(true);
  });

  document.getElementById('uploadImage').addEventListener('change', (e) => {
    const file = e.target.files?.[0];
    if (!file) return;
    const img = new Image();
    img.onload = () => {
      vision.setUploadedImage(img);
      document.getElementById('btnClearUpload').style.display = 'inline-block';
      stepSimulation(true);
    };
    img.src = URL.createObjectURL(file);
  });
  document.getElementById('btnClearUpload').addEventListener('click', (e) => {
    vision.clearUploadedImage();
    e.target.style.display = 'none';
    document.getElementById('uploadImage').value = '';
    stepSimulation(true);
  });

  document.getElementById('btnExportGeoJSON').addEventListener('click', () => {
    if (!latestAgentOutput) return;
    downloadFile('detections.geojson', JSON.stringify(toGeoJSON(latestAgentOutput.fusedDetections), null, 2), 'application/geo+json');
  });
  document.getElementById('btnExportCSV').addEventListener('click', () => {
    if (!latestAgentOutput) return;
    downloadFile('detections.csv', toCSV(latestAgentOutput.fusedDetections), 'text/csv');
  });
  document.getElementById('btnRecordVideo').addEventListener('click', (e) => {
    if (!mediaRecorder || mediaRecorder.state === 'inactive') {
      const stream = uavCanvas.captureStream(15);
      recordedChunks = [];
      mediaRecorder = new MediaRecorder(stream, { mimeType: 'video/webm' });
      mediaRecorder.ondataavailable = ev => { if (ev.data.size > 0) recordedChunks.push(ev.data); };
      mediaRecorder.onstop = () => {
        const blob = new Blob(recordedChunks, { type: 'video/webm' });
        const url = URL.createObjectURL(blob);
        const a = document.createElement('a');
        a.href = url; a.download = 'annotated_uav_mission.webm';
        a.click(); URL.revokeObjectURL(url);
      };
      mediaRecorder.start();
      e.target.textContent = 'Stop & Save Video';
      e.target.classList.add('danger');
    } else {
      mediaRecorder.stop();
      e.target.textContent = 'Record Video (WebM)';
      e.target.classList.remove('danger');
    }
  });

  // Initial render + 5 Hz UI simulation loop
  stepSimulation(true);
  setInterval(() => stepSimulation(false), 200);
})(window);
