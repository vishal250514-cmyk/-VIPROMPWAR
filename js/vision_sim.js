/**
 * UAV RGB + Thermal (LWIR) Vision Simulator & Georeferencing Detector
 * Projects 3D world entities onto the moving UAV camera, runs simulated RGB/Thermal
 * fusion + keyframe-skipping tracker, and invokes GeoRef 2D->3D ray-DEM projection.
 */
(function (global) {
  'use strict';

  const CLASS_COLORS = {
    person: '#facc15',
    vehicle: '#38bdf8',
    building: '#fb923c',
    road_segment: '#f43f5e',
    flooded_zone: '#22d3ee',
    debris_field: '#a78bfa'
  };

  const DAMAGE_COLORS = {
    intact: '#22c55e',
    minor_partial: '#f59e0b',
    major_collapsed: '#ef4444',
    inundated: '#06b6d4'
  };

  class UAVVisionEngine {
    constructor(canvas, scenario) {
      this.canvas = canvas;
      this.ctx = canvas.getContext('2d');
      this.scenario = scenario;
      this.frameIdx = 0;
      this.lastKeyframeIdx = -999;
      this.lastDetections = [];
      this.uploadedImage = null;
      this.uploadedMode = false;

      // Runtime options controlled from UI
      this.options = {
        sensorMode: 'fusion',     // 'rgb' | 'thermal' | 'fusion'
        smokeOcclusion: false,
        mitigatedGeoref: true,
        keyframeSkipN: 5,
        precisionMode: 'FP16+INT8',
        thermalTempC: 68
      };
    }

    setUploadedImage(img) {
      this.uploadedImage = img;
      this.uploadedMode = !!img;
    }

    clearUploadedImage() {
      this.uploadedImage = null;
      this.uploadedMode = false;
    }

    /**
     * Step simulation & render annotated UAV frame at canvas resolution (960x540 display scaled from 1920x1080 K)
     */
    renderAndDetect(missionSec) {
      const ctx = this.ctx;
      const W = this.canvas.width;
      const H = this.canvas.height;
      const sx = W / this.scenario.CAMERA_K.imgW;
      const sy = H / this.scenario.CAMERA_K.imgH;

      const telemPacket = this.scenario.getUAVTelemetryAt(missionSec, this.options.mitigatedGeoref);
      const trueCamENU = telemPacket.trueENU;
      const R_true = global.GeoRef.buildCameraToENURotation(telemPacket.truePose);

      const isThermal = this.options.sensorMode === 'thermal';
      const isFusion = this.options.sensorMode === 'fusion';

      // If user uploaded a custom UAV/satellite image, analyze it visually + overlay georef detections
      if (this.uploadedMode && this.uploadedImage) {
        return this._renderUploadedFrame(ctx, W, H, sx, sy, telemPacket, isThermal, isFusion);
      }

      // 1. Background terrain / floodwater rendering
      ctx.save();
      if (isThermal) {
        ctx.fillStyle = '#0c1222';
      } else {
        ctx.fillStyle = '#1f2b24';
      }
      ctx.fillRect(0, 0, W, H);

      // Draw ground grid & river channel projected into perspective camera view
      this._drawGroundEnvironment(ctx, sx, sy, trueCamENU, R_true, isThermal);

      // 2. Project 3D world entities onto camera frame
      const visibleEntities = [];
      for (const ent of this.scenario.WORLD_ENTITIES) {
        const animPos = this._getAnimatedPosition(ent, missionSec);
        const proj = global.GeoRef.projectENUToPixel(
          animPos, trueCamENU, R_true, this.scenario.CAMERA_K, this.scenario.CAMERA_DIST
        );
        if (!proj) continue;
        if (proj.u < -80 || proj.u > 2000 || proj.v < -80 || proj.v > 1160) continue;

        // Compute perspective bbox dimensions in 1920x1080 space
        const pxScale = this.scenario.CAMERA_K.fx / Math.max(25, proj.depth);
        const boxW = Math.max(24, ent.dims.w * pxScale * 1.15);
        const boxH = Math.max(26, (ent.dims.h + 0.5 * ent.dims.l) * pxScale * 0.9);
        const x1 = proj.u - boxW * 0.5;
        const y2 = proj.v;
        const x2 = proj.u + boxW * 0.5;
        const y1 = proj.v - boxH;

        this._drawEntityVisual(ctx, ent, x1 * sx, y1 * sy, (x2 - x1) * sx, (y2 - y1) * sy, isThermal, isFusion);
        visibleEntities.push({ ent, animPos, bbox1080: [x1, y1, x2, y2], depth: proj.depth });
      }

      // 3. Smoke / Cloud Occlusion Simulation
      if (this.options.smokeOcclusion && !isThermal) {
        const grad = ctx.createRadialGradient(W * 0.45, H * 0.48, 30, W * 0.45, H * 0.48, W * 0.52);
        grad.addColorStop(0, isFusion ? 'rgba(148,163,184,0.38)' : 'rgba(148,163,184,0.82)');
        grad.addColorStop(1, isFusion ? 'rgba(71,85,105,0.22)' : 'rgba(71,85,105,0.68)');
        ctx.fillStyle = grad;
        ctx.fillRect(0, 0, W, H);
      }

      // 4. Keyframe Gating & Edge Inference / Optical Flow Propagation
      this.frameIdx++;
      const effectiveSkip = this.options.thermalTempC >= 80
        ? Math.max(this.options.keyframeSkipN, 10)
        : this.options.keyframeSkipN;
      const isKeyframe = (this.frameIdx - this.lastKeyframeIdx) >= effectiveSkip;

      let detections = [];
      const sigmas = this.options.mitigatedGeoref
        ? { gnssHorizM: 1.0, gnssVertM: 1.4, angleDeg: 0.42, demVertM: 1.6, pixelPx: 2.0 }
        : { gnssHorizM: 4.5, gnssVertM: 4.0, angleDeg: 1.80, demVertM: 4.5, pixelPx: 3.5 };

      const ts = new Date(Date.UTC(2026, 11, 1, 3, 42, Math.floor(missionSec % 60), Math.floor((missionSec % 1) * 1000))).toISOString();

      if (isKeyframe || this.lastDetections.length === 0) {
        this.lastKeyframeIdx = this.frameIdx;
        let idx = 0;
        for (const item of visibleEntities) {
          const { ent, bbox1080 } = item;
          // Simulate RGB-only occlusion drop under heavy smoke if thermal fusion is OFF
          if (this.options.smokeOcclusion && this.options.sensorMode === 'rgb' && ent.object_class === 'person') {
            continue;
          }
          // Anchor point: bottom-center for ground objects, center for area zones
          const isArea = ent.object_class === 'flooded_zone' || ent.object_class === 'debris_field';
          const anchorU = 0.5 * (bbox1080[0] + bbox1080[2]);
          const anchorV = isArea ? 0.5 * (bbox1080[1] + bbox1080[3]) : bbox1080[3];

          if (anchorU < 10 || anchorU > 1910 || anchorV < 10 || anchorV > 1070) continue;

          const geo = global.GeoRef.georeferencePixel(
            anchorU,
            anchorV,
            telemPacket.measuredTelemetry,
            this.scenario.CAMERA_K,
            this.scenario.CAMERA_DIST,
            this.scenario.DEM,
            this.scenario.frame,
            sigmas
          );
          if (!geo.ok) continue;

          // Confidence calibrated by sensor mode + smoke + quantization
          let conf = ent.object_class === 'person' ? 0.89 : 0.92;
          if (this.options.smokeOcclusion) {
            conf = this.options.sensorMode === 'fusion' ? conf - 0.05 : this.options.sensorMode === 'thermal' ? conf - 0.08 : conf - 0.34;
          }
          if (this.options.precisionMode === 'INT8-Naive') conf -= 0.04;
          conf = Number(Math.max(0.28, Math.min(0.98, conf)).toFixed(2));

          detections.push({
            detection_id: `det-uav03-${this.frameIdx}-${String(++idx).padStart(3, '0')}`,
            track_id: `trk-${ent.id}`,
            gt_id: ent.id,
            gtLat: ent.gtLat,
            gtLon: ent.gtLon,
            timestamp: ts,
            source_type: 'uav',
            object_class: ent.object_class,
            damage_state: ent.damage_state,
            confidence: conf,
            bbox_xyxy: bbox1080.map(v => Number(v.toFixed(1))),
            anchor_uv: [anchorU, anchorV],
            latitude: Number(geo.lat.toFixed(6)),
            longitude: Number(geo.lon.toFixed(6)),
            altitude_m: Number(geo.altMSL.toFixed(2)),
            estimated_pos_error_m: geo.estimatedPosErrorM,
            lookAngleDeg: Number(geo.lookAngleDeg.toFixed(1)),
            radiusM: ent.radiusM,
            waterDepthM: ent.waterDepthM,
            priority_score: 0
          });
        }
        this.lastDetections = detections;
      } else {
        // Inter-frame lightweight optical flow propagation
        detections = this.lastDetections.map(d => ({ ...d, propagated: true }));
      }

      // 5. Draw Detection Overlays + Telemetry HUD
      this._drawDetectionOverlays(ctx, detections, sx, sy);
      this._drawHUD(ctx, W, H, telemPacket, detections, isKeyframe);
      ctx.restore();

      return { telemetry: telemPacket, detections, isKeyframe };
    }

    _getAnimatedPosition(ent, missionSec) {
      if (!ent.moving) return ent.gtENU;
      const t = (missionSec % 12) - 6;
      const E = ent.gtENU[0] + ent.moving.vx * t;
      const N = ent.gtENU[1] + ent.moving.vy * t;
      return [E, N, this.scenario.DEM.sample(E, N)];
    }

    _drawGroundEnvironment(ctx, sx, sy, camENU, R_cam, isThermal) {
      const K = this.scenario.CAMERA_K;
      const D = this.scenario.CAMERA_DIST;

      // Project Adyar River water polygon
      const riverPts = [
        [-700, -165], [700, 10], [700, 105], [-700, -65]
      ];
      ctx.beginPath();
      let valid = 0;
      riverPts.forEach(([E, N], i) => {
        const p = global.GeoRef.projectENUToPixel([E, N, this.scenario.DEM.sample(E, N)], camENU, R_cam, K, D);
        if (p) {
          valid++;
          if (i === 0) ctx.moveTo(p.u * sx, p.v * sy);
          else ctx.lineTo(p.u * sx, p.v * sy);
        }
      });
      if (valid >= 3) {
        ctx.closePath();
        ctx.fillStyle = isThermal ? 'rgba(14, 116, 144, 0.38)' : 'rgba(21, 94, 117, 0.72)';
        ctx.fill();
      }

      // Project road edges
      const nodeMap = new Map(this.scenario.NODES.map(n => [n.id, n]));
      for (const edge of this.scenario.EDGES) {
        if (edge.isWaterChannel) continue;
        const u = nodeMap.get(edge.from), v = nodeMap.get(edge.to);
        const p1 = global.GeoRef.projectENUToPixel(u.enu, camENU, R_cam, K, D);
        const p2 = global.GeoRef.projectENUToPixel(v.enu, camENU, R_cam, K, D);
        if (!p1 || !p2) continue;
        ctx.beginPath();
        ctx.moveTo(p1.u * sx, p1.v * sy);
        ctx.lineTo(p2.u * sx, p2.v * sy);
        ctx.lineWidth = edge.isBridge ? 10 : 7;
        ctx.strokeStyle = isThermal ? 'rgba(100,116,139,0.45)' : '#475569';
        ctx.stroke();
      }
    }

    _drawEntityVisual(ctx, ent, x, y, w, h, isThermal, isFusion) {
      ctx.save();
      if (ent.object_class === 'flooded_zone') {
        ctx.fillStyle = isThermal ? 'rgba(6, 182, 212, 0.16)' : 'rgba(14, 165, 233, 0.28)';
        ctx.beginPath();
        ctx.ellipse(x + w / 2, y + h / 2, w * 0.55, h * 0.45, 0, 0, Math.PI * 2);
        ctx.fill();
      } else if (ent.object_class === 'building') {
        ctx.fillStyle = isThermal
          ? (ent.heatK > 304 ? 'rgba(249,115,22,0.55)' : 'rgba(71,85,105,0.65)')
          : (ent.damage_state === 'major_collapsed' ? '#57534e' : '#64748b');
        ctx.fillRect(x, y, w, h);
        ctx.strokeStyle = '#94a3b8';
        ctx.strokeRect(x, y, w, h);
      } else if (ent.object_class === 'vehicle') {
        ctx.fillStyle = isThermal ? '#fb923c' : '#e2e8f0';
        ctx.fillRect(x + w * 0.15, y + h * 0.25, w * 0.7, h * 0.55);
      } else if (ent.object_class === 'person') {
        // Warm LWIR thermal blob
        if (isThermal || isFusion) {
          const g = ctx.createRadialGradient(x + w / 2, y + h / 2, 1, x + w / 2, y + h / 2, Math.max(w, 12));
          g.addColorStop(0, 'rgba(254, 240, 138, 0.95)');
          g.addColorStop(0.5, 'rgba(249, 115, 22, 0.75)');
          g.addColorStop(1, 'rgba(249, 115, 22, 0)');
          ctx.fillStyle = g;
          ctx.fillRect(x - 6, y - 6, w + 12, h + 12);
        }
        ctx.fillStyle = '#fef08a';
        ctx.beginPath();
        ctx.arc(x + w / 2, y + h * 0.45, Math.max(3, w * 0.2), 0, Math.PI * 2);
        ctx.fill();
      } else if (ent.object_class === 'debris_field' || ent.object_class === 'road_segment') {
        ctx.fillStyle = isThermal ? 'rgba(168,85,247,0.4)' : 'rgba(120,113,108,0.85)';
        ctx.fillRect(x, y, w, h);
      }
      ctx.restore();
    }

    _drawDetectionOverlays(ctx, detections, sx, sy) {
      ctx.font = '600 11px ui-monospace, SFMono-Regular, Menlo, monospace';
      for (const d of detections) {
        const [x1, y1, x2, y2] = d.bbox_xyxy;
        const rx = x1 * sx, ry = y1 * sy, rw = (x2 - x1) * sx, rh = (y2 - y1) * sy;
        const dmgCol = DAMAGE_COLORS[d.damage_state] || '#e2e8f0';
        const clsCol = CLASS_COLORS[d.object_class] || '#ffffff';

        ctx.strokeStyle = d.object_class === 'person' ? clsCol : dmgCol;
        ctx.lineWidth = d.object_class === 'person' ? 2.2 : 1.8;
        if (d.propagated) ctx.setLineDash([4, 3]);
        else ctx.setLineDash([]);
        ctx.strokeRect(rx, ry, rw, rh);
        ctx.setLineDash([]);

        // Ground-contact anchor crosshair
        const ax = d.anchor_uv[0] * sx, ay = d.anchor_uv[1] * sy;
        ctx.fillStyle = '#ffffff';
        ctx.beginPath();
        ctx.arc(ax, ay, 3, 0, Math.PI * 2);
        ctx.fill();

        const label = `${d.object_class} [${d.damage_state}] ${(d.confidence * 100).toFixed(0)}% ±${d.estimated_pos_error_m}m`;
        const tw = ctx.measureText(label).width + 8;
        ctx.fillStyle = 'rgba(15, 23, 42, 0.85)';
        ctx.fillRect(rx, Math.max(26, ry - 16), tw, 15);
        ctx.fillStyle = d.object_class === 'person' ? clsCol : dmgCol;
        ctx.fillText(label, rx + 4, Math.max(37, ry - 5));
      }
    }

    _drawHUD(ctx, W, H, telem, detections, isKeyframe) {
      const m = telem.measuredTelemetry;
      ctx.fillStyle = 'rgba(2, 6, 23, 0.78)';
      ctx.fillRect(0, 0, W, 26);

      ctx.font = '600 11px ui-monospace, SFMono-Regular, Menlo, monospace';
      ctx.fillStyle = '#38bdf8';
      const hudLeft = `UAV-03 | ${this.options.sensorMode.toUpperCase()} | ${m.fixType} | AGL:${m.aglM.toFixed(1)}m | Pitch:${m.gimbalPitchDeg.toFixed(1)}°`;
      ctx.fillText(hudLeft, 10, 17);

      const infTag = isKeyframe ? 'KEYFRAME: TRT-INFER' : 'TRACK: KLT-FLOW';
      ctx.fillStyle = isKeyframe ? '#22c55e' : '#f59e0b';
      ctx.fillText(`${infTag} | DET:${detections.length} | ${this.options.precisionMode}`, W - 360, 17);

      if (!this.options.mitigatedGeoref) {
        ctx.fillStyle = 'rgba(239, 68, 68, 0.88)';
        ctx.fillRect(10, H - 30, 390, 22);
        ctx.fillStyle = '#ffffff';
        ctx.fillText('WARNING: RAW GNSS/UNCALIBRATED GIMBAL (MPE > 10m)', 18, H - 15);
      }
      if (this.options.thermalTempC >= 80) {
        ctx.fillStyle = 'rgba(245, 158, 11, 0.9)';
        ctx.fillRect(W - 290, H - 30, 280, 22);
        ctx.fillStyle = '#0f172a';
        ctx.fillText(`JETSON THERMAL THROTTLE (${this.options.thermalTempC}°C)`, W - 282, H - 15);
      }
    }

    /**
     * Client-side visual analysis on an uploaded UAV/satellite image
     */
    _renderUploadedFrame(ctx, W, H, sx, sy, telemPacket, isThermal, isFusion) {
      ctx.drawImage(this.uploadedImage, 0, 0, W, H);
      if (isThermal) {
        ctx.fillStyle = 'rgba(15, 23, 42, 0.45)';
        ctx.fillRect(0, 0, W, H);
      }

      // Simple real pixel-grid salience / flood-blue / warm-spot heuristic on uploaded canvas
      const imgData = ctx.getImageData(0, 0, W, H).data;
      const detections = [];
      const ts = new Date().toISOString();
      // Sample 4x3 grid cells for color/contrast cues so ANY uploaded disaster photo yields real georeferenced bboxes
      const cellW = W / 4, cellH = H / 3;
      let idx = 0;
      for (let gy = 0; gy < 3; gy++) {
        for (let gx = 0; gx < 4; gx++) {
          let rSum = 0, gSum = 0, bSum = 0, cnt = 0;
          for (let py = Math.floor(gy * cellH); py < Math.floor((gy + 1) * cellH); py += 8) {
            for (let px = Math.floor(gx * cellW); px < Math.floor((gx + 1) * cellW); px += 8) {
              const o = (py * W + px) * 4;
              rSum += imgData[o]; gSum += imgData[o + 1]; bSum += imgData[o + 2]; cnt++;
            }
          }
          const r = rSum / cnt, g = gSum / cnt, b = bSum / cnt;
          let objClass = null, dmg = 'minor_partial', conf = 0.78;
          if (b > r + 15 && b > 95) {
            objClass = 'flooded_zone'; dmg = 'inundated'; conf = 0.86;
          } else if (r > 155 && g < 120 && b < 110) {
            objClass = 'building'; dmg = 'major_collapsed'; conf = 0.81;
          } else if (Math.abs(r - g) < 12 && r > 90 && r < 145 && gy >= 1) {
            objClass = 'debris_field'; dmg = 'major_collapsed'; conf = 0.74;
          }
          if (objClass && detections.length < 6) {
            const x1 = (gx * cellW + 18) / sx, y1 = (gy * cellH + 18) / sy;
            const x2 = ((gx + 1) * cellW - 18) / sx, y2 = ((gy + 1) * cellH - 18) / sy;
            const au = 0.5 * (x1 + x2), av = y2;
            const geo = global.GeoRef.georeferencePixel(
              au, av, telemPacket.measuredTelemetry, this.scenario.CAMERA_K, this.scenario.CAMERA_DIST,
              this.scenario.DEM, this.scenario.frame
            );
            if (geo.ok) {
              detections.push({
                detection_id: `det-upload-${++idx}`,
                track_id: `trk-up-${idx}`,
                timestamp: ts,
                source_type: 'uav',
                object_class: objClass,
                damage_state: dmg,
                confidence: conf,
                bbox_xyxy: [x1, y1, x2, y2].map(v => Number(v.toFixed(1))),
                anchor_uv: [au, av],
                latitude: Number(geo.lat.toFixed(6)),
                longitude: Number(geo.lon.toFixed(6)),
                altitude_m: Number(geo.altMSL.toFixed(2)),
                estimated_pos_error_m: geo.estimatedPosErrorM,
                priority_score: 0
              });
            }
          }
        }
      }
      this._drawDetectionOverlays(ctx, detections, sx, sy);
      this._drawHUD(ctx, W, H, telemPacket, detections, true);
      return { telemetry: telemPacket, detections, isKeyframe: true };
    }
  }

  global.VisionSim = {
    UAVVisionEngine,
    CLASS_COLORS,
    DAMAGE_COLORS
  };
})(window);
