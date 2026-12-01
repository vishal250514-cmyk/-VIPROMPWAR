/**
 * Exact 3D-to-2D & 2D-to-3D Georeferencing Pipeline
 * Supports Brown-Conrady lens undistortion, ZYX aerospace Euler frames,
 * EGM2008 geoid offset, bilinear DEM ray-bisection, and Jacobian MPE propagation.
 */
(function (global) {
  'use strict';

  const DEG2RAD = Math.PI / 180;
  const RAD2DEG = 180 / Math.PI;
  const WGS84_A = 6378137.0;
  const WGS84_F = 1.0 / 298.257223563;
  const WGS84_E2 = 2 * WGS84_F - WGS84_F * WGS84_F;

  class GeoReferenceFrame {
    constructor(originLat, originLon, geoidUndulationM = -91.2) {
      this.originLat = originLat;
      this.originLon = originLon;
      this.geoidN = geoidUndulationM; // EGM2008 N (Chennai ~ -91.2m)

      const latRad = originLat * DEG2RAD;
      const sinLat = Math.sin(latRad);
      const denom = Math.sqrt(1 - WGS84_E2 * sinLat * sinLat);
      this.R_N = WGS84_A / denom;
      this.R_M = (WGS84_A * (1 - WGS84_E2)) / Math.pow(1 - WGS84_E2 * sinLat * sinLat, 1.5);
      this.cosLat0 = Math.cos(latRad);
    }

    latLonAltToENU(lat, lon, altMSL) {
      const dLat = (lat - this.originLat) * DEG2RAD;
      const dLon = (lon - this.originLon) * DEG2RAD;
      return [
        dLon * this.R_N * this.cosLat0, // East (m)
        dLat * this.R_M,                // North (m)
        altMSL                          // Up (orthometric m)
      ];
    }

    enuToLatLonAlt(E, N, U) {
      const lat = this.originLat + (N / this.R_M) * RAD2DEG;
      const lon = this.originLon + (E / (this.R_N * this.cosLat0)) * RAD2DEG;
      return { lat, lon, altMSL: U, altEllip: U + this.geoidN };
    }
  }

  /**
   * Bilinearly interpolated 2D DEM Surface in local ENU coordinates
   */
  class DEMSurface {
    constructor(minE, minN, cellSizeM, cols, rows, heightsM) {
      this.minE = minE;
      this.minN = minN;
      this.cellSize = cellSizeM;
      this.cols = cols;
      this.rows = rows;
      this.heights = heightsM; // Float32Array length rows * cols
    }

    sample(E, N) {
      const gx = (E - this.minE) / this.cellSize;
      const gy = (N - this.minN) / this.cellSize;
      const x0 = Math.max(0, Math.min(this.cols - 2, Math.floor(gx)));
      const y0 = Math.max(0, Math.min(this.rows - 2, Math.floor(gy)));
      const tx = Math.max(0, Math.min(1, gx - x0));
      const ty = Math.max(0, Math.min(1, gy - y0));

      const h00 = this.heights[y0 * this.cols + x0];
      const h10 = this.heights[y0 * this.cols + (x0 + 1)];
      const h01 = this.heights[(y0 + 1) * this.cols + x0];
      const h11 = this.heights[(y0 + 1) * this.cols + (x0 + 1)];

      const h0 = h00 * (1 - tx) + h10 * tx;
      const h1 = h01 * (1 - tx) + h11 * tx;
      return h0 * (1 - ty) + h1 * ty;
    }
  }

  // 3x3 Matrix Helpers
  function rotX(rad) {
    const c = Math.cos(rad), s = Math.sin(rad);
    return [1, 0, 0, 0, c, -s, 0, s, c];
  }
  function rotY(rad) {
    const c = Math.cos(rad), s = Math.sin(rad);
    return [c, 0, s, 0, 1, 0, -s, 0, c];
  }
  function rotZ(rad) {
    const c = Math.cos(rad), s = Math.sin(rad);
    return [c, -s, 0, s, c, 0, 0, 0, 1];
  }
  function mat3Mul(A, B) {
    const C = new Array(9);
    for (let r = 0; r < 3; r++) {
      for (let c = 0; c < 3; c++) {
        C[r * 3 + c] =
          A[r * 3 + 0] * B[0 * 3 + c] +
          A[r * 3 + 1] * B[1 * 3 + c] +
          A[r * 3 + 2] * B[2 * 3 + c];
      }
    }
    return C;
  }
  function mat3Vec(M, v) {
    return [
      M[0] * v[0] + M[1] * v[1] + M[2] * v[2],
      M[3] * v[0] + M[4] * v[1] + M[5] * v[2],
      M[6] * v[0] + M[7] * v[1] + M[8] * v[2]
    ];
  }
  function mat3Transpose(M) {
    return [M[0], M[3], M[6], M[1], M[4], M[7], M[2], M[5], M[8]];
  }

  // Camera (X-right, Y-down, Z-fwd) -> FRD (X-fwd, Y-right, Z-down)
  const R_CAM_TO_FRD = [
    0, 0, 1,
    1, 0, 0,
    0, 1, 0
  ];
  // NED (N, E, D) -> ENU (E, N, U)
  const R_NED_TO_ENU = [
    0, 1, 0,
    1, 0, 0,
    0, 0, -1
  ];

  function eulerZYX(yawDeg, pitchDeg, rollDeg) {
    return mat3Mul(rotZ(yawDeg * DEG2RAD), mat3Mul(rotY(pitchDeg * DEG2RAD), rotX(rollDeg * DEG2RAD)));
  }

  /**
   * Build R_{cam -> ENU} from UAV body & gimbal angles
   */
  function buildCameraToENURotation(pose) {
    const R_body = eulerZYX(pose.yawDeg, pose.pitchDeg, pose.rollDeg);
    const R_gimbal = eulerZYX(pose.gimbalYawDeg, pose.gimbalPitchDeg, pose.gimbalRollDeg);
    const R_cam_to_ned = mat3Mul(R_body, mat3Mul(R_gimbal, R_CAM_TO_FRD));
    return mat3Mul(R_NED_TO_ENU, R_cam_to_ned);
  }

  /**
   * Undistort pixel (u, v) via 5-step fixed-point Newton-Raphson inversion
   * of Brown-Conrady radial (k1, k2, k3) + tangential (p1, p2) model.
   */
  function undistortPixel(u, v, K, dist) {
    const xd = (u - K.cx) / K.fx;
    const yd = (v - K.cy) / K.fy;
    let xn = xd;
    let yn = yd;
    const k1 = dist.k1 || 0, k2 = dist.k2 || 0, k3 = dist.k3 || 0;
    const p1 = dist.p1 || 0, p2 = dist.p2 || 0;

    for (let i = 0; i < 6; i++) {
      const r2 = xn * xn + yn * yn;
      const radial = 1 + k1 * r2 + k2 * r2 * r2 + k3 * r2 * r2 * r2;
      const dx = 2 * p1 * xn * yn + p2 * (r2 + 2 * xn * xn);
      const dy = p1 * (r2 + 2 * yn * yn) + 2 * p2 * xn * yn;
      xn = (xd - dx) / radial;
      yn = (yd - dy) / radial;
    }
    const norm = Math.sqrt(xn * xn + yn * yn + 1);
    return [xn / norm, yn / norm, 1 / norm];
  }

  /**
   * Distort normalized camera coords & project to pixel (u, v)
   */
  function projectENUToPixel(ptENU, camENU, R_cam_to_enu, K, dist) {
    const R_enu_to_cam = mat3Transpose(R_cam_to_enu);
    const diff = [ptENU[0] - camENU[0], ptENU[1] - camENU[1], ptENU[2] - camENU[2]];
    const pc = mat3Vec(R_enu_to_cam, diff);
    if (pc[2] <= 1.0) return null; // Behind camera

    const xn = pc[0] / pc[2];
    const yn = pc[1] / pc[2];
    const r2 = xn * xn + yn * yn;
    const k1 = dist.k1 || 0, k2 = dist.k2 || 0, k3 = dist.k3 || 0;
    const p1 = dist.p1 || 0, p2 = dist.p2 || 0;
    const radial = 1 + k1 * r2 + k2 * r2 * r2 + k3 * r2 * r2 * r2;

    const xd = xn * radial + 2 * p1 * xn * yn + p2 * (r2 + 2 * xn * xn);
    const yd = yn * radial + p1 * (r2 + 2 * yn * yn) + 2 * p2 * xn * yn;

    return {
      u: K.fx * xd + K.cx,
      v: K.fy * yd + K.cy,
      depth: pc[2]
    };
  }

  /**
   * Ray-DEM intersection via coarse marching + 12-step bisection
   */
  function intersectRayWithDEM(camENU, rayENU, dem) {
    // Reject upward or near-horizon rays
    if (rayENU[2] >= -0.05) {
      return { ok: false, reason: 'horizon_ray_rejected' };
    }
    const agl = Math.max(5.0, camENU[2] - dem.sample(camENU[0], camENU[1]));
    let tPrev = Math.max(2.0, (0.4 * agl) / Math.abs(rayENU[2]));
    const step = 4.0;
    const maxT = 2500.0;

    let hit = false;
    let tCurr = tPrev;
    for (let t = tPrev; t <= maxT; t += step) {
      const E = camENU[0] + t * rayENU[0];
      const N = camENU[1] + t * rayENU[1];
      const U = camENU[2] + t * rayENU[2];
      const zTerrain = dem.sample(E, N);
      if (U <= zTerrain) {
        tCurr = t;
        tPrev = Math.max(0.5, t - step);
        hit = true;
        break;
      }
    }
    if (!hit) return { ok: false, reason: 'no_dem_intersection' };

    // 12-step bisection (< 1 mm precision)
    let lo = tPrev, hi = tCurr;
    for (let i = 0; i < 12; i++) {
      const mid = 0.5 * (lo + hi);
      const E = camENU[0] + mid * rayENU[0];
      const N = camENU[1] + mid * rayENU[1];
      const U = camENU[2] + mid * rayENU[2];
      if (U <= dem.sample(E, N)) {
        hi = mid;
      } else {
        lo = mid;
      }
    }
    const tStar = 0.5 * (lo + hi);
    const E = camENU[0] + tStar * rayENU[0];
    const N = camENU[1] + tStar * rayENU[1];
    const U = dem.sample(E, N);
    const lookAngleDeg = Math.acos(Math.min(1, Math.max(-1, -rayENU[2]))) * RAD2DEG;
    return { ok: true, enu: [E, N, U], rangeM: tStar, lookAngleDeg };
  }

  /**
   * Full Georeferencing + Jacobian Covariance Error Propagation
   * Returns { lat, lon, altMSL, enu, estimatedPosErrorM, lookAngleDeg, ok }
   */
  function georeferencePixel(u, v, telemetry, K, dist, dem, frame, sensorSigmas) {
    // Rolling-shutter row compensation
    const readoutTimeS = telemetry.rollingShutterS || 0.015;
    const rowFraction = v / (K.imgH || 1080);
    const dtRow = (rowFraction - 0.5) * readoutTimeS;

    const compensatedPose = {
      yawDeg: telemetry.yawDeg + (telemetry.yawRateDegS || 0) * dtRow,
      pitchDeg: telemetry.pitchDeg + (telemetry.pitchRateDegS || 0) * dtRow,
      rollDeg: telemetry.rollDeg + (telemetry.rollRateDegS || 0) * dtRow,
      gimbalYawDeg: telemetry.gimbalYawDeg,
      gimbalPitchDeg: telemetry.gimbalPitchDeg,
      gimbalRollDeg: telemetry.gimbalRollDeg
    };

    const gnssENU = frame.latLonAltToENU(telemetry.lat, telemetry.lon, telemetry.altMSL);
    // Lever arm offset in body frame (e.g. camera mounted 0.18m below & 0.12m ahead of GNSS)
    const leverBody = telemetry.leverArmBody || [0.12, 0.0, 0.18];
    const R_body_ned = eulerZYX(compensatedPose.yawDeg, compensatedPose.pitchDeg, compensatedPose.rollDeg);
    const leverENU = mat3Vec(R_NED_TO_ENU, mat3Vec(R_body_ned, leverBody));
    const camENU = [gnssENU[0] + leverENU[0], gnssENU[1] + leverENU[1], gnssENU[2] + leverENU[2]];

    const rCam = undistortPixel(u, v, K, dist);
    const R_cam_enu = buildCameraToENURotation(compensatedPose);
    const rayENU = mat3Vec(R_cam_enu, rCam);

    const isect = intersectRayWithDEM(camENU, rayENU, dem);
    if (!isect.ok) return isect;

    // Numerical Jacobian for horizontal error propagation (CE95 proxy)
    const sig = sensorSigmas || {
      gnssHorizM: 1.1,
      gnssVertM: 1.5,
      angleDeg: 0.45,
      demVertM: 1.8,
      pixelPx: 2.0
    };

    // Perturbations: GNSS_E, GNSS_N, GNSS_U, Yaw, Pitch, Roll, DEM_Z, Pixel
    const epsAng = 0.05;
    const epsPx = 1.0;
    const baseE = isect.enu[0], baseN = isect.enu[1];

    function evalShift(dPose, du, dv, dZ) {
      const p2 = Object.assign({}, compensatedPose, dPose);
      const R2 = buildCameraToENURotation(p2);
      const rc2 = undistortPixel(u + du, v + dv, K, dist);
      const ray2 = mat3Vec(R2, rc2);
      const res = intersectRayWithDEM([camENU[0], camENU[1], camENU[2] + dZ], ray2, dem);
      return res.ok ? [res.enu[0] - baseE, res.enu[1] - baseN] : [0, 0];
    }

    const dYaw = evalShift({ gimbalYawDeg: compensatedPose.gimbalYawDeg + epsAng }, 0, 0, 0);
    const dPitch = evalShift({ gimbalPitchDeg: compensatedPose.gimbalPitchDeg + epsAng }, 0, 0, 0);
    const dRoll = evalShift({ gimbalRollDeg: compensatedPose.gimbalRollDeg + epsAng }, 0, 0, 0);
    const dPx = evalShift({}, epsPx, epsPx, 0);
    const dAlt = evalShift({}, 0, 0, 1.0);

    const varAng =
      Math.pow((Math.hypot(dYaw[0], dYaw[1]) / epsAng) * sig.angleDeg, 2) +
      Math.pow((Math.hypot(dPitch[0], dPitch[1]) / epsAng) * sig.angleDeg, 2) +
      Math.pow((Math.hypot(dRoll[0], dRoll[1]) / epsAng) * sig.angleDeg, 2);

    const varPx = Math.pow((Math.hypot(dPx[0], dPx[1]) / Math.SQRT2) * sig.pixelPx, 2);
    const varDem = Math.pow(Math.hypot(dAlt[0], dAlt[1]) * Math.hypot(sig.gnssVertM, sig.demVertM), 2);
    const varGnss = sig.gnssHorizM * sig.gnssHorizM;

    const sigmaRadial1 = Math.sqrt(varGnss + varAng + varPx + varDem);
    const ce95 = 1.7308 * sigmaRadial1; // 2D Rayleigh 95% multiplier ~2.4477 * sigma_1axis (~1.73*radial)

    const wgs = frame.enuToLatLonAlt(isect.enu[0], isect.enu[1], isect.enu[2]);
    return {
      ok: true,
      lat: wgs.lat,
      lon: wgs.lon,
      altMSL: wgs.altMSL,
      enu: isect.enu,
      rangeM: isect.rangeM,
      lookAngleDeg: isect.lookAngleDeg,
      sigma1M: sigmaRadial1,
      estimatedPosErrorM: Number(ce95.toFixed(2))
    };
  }

  /**
   * Evaluate MPE, RMSE, CE90, CE95 across ground-truth GCPs / objects
   */
  function evaluateMPE(records, frame) {
    if (!records.length) return null;
    const errors = records.map(r => {
      const pPred = frame.latLonAltToENU(r.predLat, r.predLon, 0);
      const pGt = frame.latLonAltToENU(r.gtLat, r.gtLon, 0);
      const err = Math.hypot(pPred[0] - pGt[0], pPred[1] - pGt[1]);
      return { id: r.id, err, lookAngleDeg: r.lookAngleDeg || 35, className: r.object_class };
    });
    const sorted = errors.map(e => e.err).sort((a, b) => a - b);
    const sum = sorted.reduce((a, b) => a + b, 0);
    const sqSum = sorted.reduce((a, b) => a + b * b, 0);
    const mpe = sum / sorted.length;
    const rmse = Math.sqrt(sqSum / sorted.length);
    const ce90 = sorted[Math.min(sorted.length - 1, Math.floor(0.90 * sorted.length))];
    const ce95 = sorted[Math.min(sorted.length - 1, Math.floor(0.95 * sorted.length))];

    return {
      count: errors.length,
      mpeM: Number(mpe.toFixed(2)),
      rmseM: Number(rmse.toFixed(2)),
      ce90M: Number(ce90.toFixed(2)),
      ce95M: Number(ce95.toFixed(2)),
      maxErrM: Number(sorted[sorted.length - 1].toFixed(2)),
      targetMet: mpe <= 10.0,
      samples: errors
    };
  }

  global.GeoRef = {
    GeoReferenceFrame,
    DEMSurface,
    buildCameraToENURotation,
    undistortPixel,
    projectENUToPixel,
    intersectRayWithDEM,
    georeferencePixel,
    evaluateMPE
  };
})(window);
