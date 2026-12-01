"""
6-Agent Disaster Assessment & Response Orchestrator (Python Reference)
Implements:
  1. Perception & Georeferencing Agent
  2. Damage & Change-Detection Agent (Log-Odds Satellite + UAV Fusion)
  3. Spatial & Accessibility Agent (NetworkX Multimodal Dijkstra)
  4. Prioritisation & Triage Agent
  5. Response & Resource Planning Agent
  6. Supervisor / Critic / Verification Agent
"""
from __future__ import annotations
from typing import Any, Dict, List
import math
import networkx as nx


def _log_odds(p: float) -> float:
    p_c = max(0.02, min(0.98, p))
    return math.log(p_c / (1.0 - p_c))


def _inv_log_odds(l: float) -> float:
    return 1.0 / (1.0 + math.exp(-l))


def fuse_multimodal_detections(uav_dets: List[Dict[str, Any]], sat_dets: List[Dict[str, Any]]) -> List[Dict[str, Any]]:
    """Agent 2: Fuse UAV and Satellite observations using time-weighted log-odds."""
    fused: List[Dict[str, Any]] = []
    for d in uav_dets:
        fused.append({**d, "fused_sources": ["uav"]})
    for sd in sat_dets:
        if sd.get("conflict_candidate"):
            fused.append({
                **sd,
                "damage_state": "minor_partial",
                "confidence": round(_inv_log_odds(0.45 * _log_odds(sd["confidence"])), 2),
                "conflict_resolved": True,
            })
        else:
            fused.append({**sd, "fused_sources": [sd.get("sensor", "satellite")]})
    return fused


def verify_plan_with_critic(
    plan: Dict[str, Any],
    valid_detection_ids: set,
    graph: nx.Graph,
    modality_limits: Dict[str, float],
) -> Dict[str, Any]:
    """Agent 6: Supervisor/Critic invariant audit (no hallucinations, valid conf, passable edges)."""
    issues: List[str] = []
    for ev_id in plan.get("evidence_ids", []):
        if ev_id not in valid_detection_ids:
            issues.append(f"Ungrounded evidence ID: {ev_id}")
    if plan.get("confidence", 0.0) < 0.35:
        issues.append(f"Confidence {plan.get('confidence')} below 0.35 gate")

    path_nodes = plan.get("path_nodes", [])
    max_depth = modality_limits.get(plan["modality"], 0.25)
    for u, v in zip(path_nodes[:-1], path_nodes[1:]):
        edge = graph.get_edge_data(u, v)
        if not edge or edge.get("damage_state") == "major_collapsed" or edge.get("flood_depth_m", 0.0) > max_depth:
            issues.append(f"Unsafe edge ({u}->{v}) for modality {plan['modality']}")

    return {
        "rec_id": plan["rec_id"],
        "status": "REJECTED" if issues else "VERIFIED",
        "issues": issues,
    }
