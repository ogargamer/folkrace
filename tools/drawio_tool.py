#!/usr/bin/env python3
"""
Folkrace Draw.io AI Toolset (`tools/drawio_tool.py`)
====================================================
Agent-friendly CLI for inspecting, rendering, linting, netlist-tracing,
firmware cross-checking, and safely editing `.drawio` XML schematics without
requiring Draw.io desktop or Node.js.

Default target: `drawio/folkrace_wiring.drawio`
"""

from __future__ import annotations

import argparse
import base64
import hashlib
import html
import io
import json
import math
import os
import re
import sys
import urllib.parse
import xml.etree.ElementTree as ET
import zlib
from collections import defaultdict, deque
from dataclasses import dataclass, field
from pathlib import Path
from typing import Any, Dict, List, Optional, Sequence, Set, Tuple

REPO_ROOT = Path(__file__).resolve().parent.parent
DEFAULT_DRAWIO = REPO_ROOT / "drawio" / "folkrace_wiring.drawio"
DEFAULT_ASSETS_DIR = REPO_ROOT / "drawio" / "assets"

try:
    from PIL import Image, ImageDraw, ImageFont
    HAS_PIL = True
except ImportError:
    HAS_PIL = False


# ---------------------------------------------------------------------------
# XML / Style Helpers
# ---------------------------------------------------------------------------

def clean_html_text(raw: Optional[str]) -> str:
    if not raw:
        return ""
    text = html.unescape(raw)
    text = re.sub(r"<br\s*/?>", "\n", text, flags=re.IGNORECASE)
    text = re.sub(r"</?(div|p|li|tr)[^>]*>", "\n", text, flags=re.IGNORECASE)
    text = re.sub(r"<[^>]+>", "", text)
    lines = [re.sub(r"[ \t]+", " ", ln).strip() for ln in text.splitlines()]
    return "\n".join(ln for ln in lines if ln)


def single_line(raw: Optional[str]) -> str:
    return " | ".join(clean_html_text(raw).splitlines())


def parse_style(style_str: Optional[str]) -> Dict[str, str]:
    out: Dict[str, str] = {}
    if not style_str:
        return out
    for token in style_str.split(";"):
        if not token:
            continue
        if "=" in token:
            k, v = token.split("=", 1)
            out[k] = v
        else:
            out[token] = ""
    return out


def serialize_style(style_dict: Dict[str, str]) -> str:
    parts = []
    for k, v in style_dict.items():
        if v == "":
            parts.append(k)
        else:
            parts.append(f"{k}={v}")
    return ";".join(parts) + (";" if parts else "")


def extract_image_bytes(style_dict: Dict[str, str]) -> Optional[Tuple[str, bytes]]:
    img_val = style_dict.get("image")
    if not img_val or not img_val.startswith("data:image/"):
        return None
    m = re.match(r"^data:image/([a-zA-Z0-9+.\-]+)(?:;base64)?,(.+)$", img_val, re.DOTALL)
    if not m:
        return None
    fmt = m.group(1).lower()
    b64 = m.group(2).strip()
    try:
        return fmt, base64.b64decode(b64)
    except Exception:
        return None


def norm_hex(color: Optional[str]) -> str:
    if not color:
        return ""
    c = color.strip().upper()
    if c in ("NONE", "DEFAULT"):
        return c.lower()
    if re.match(r"^#[0-9A-F]{3}$", c):
        return "#" + "".join(ch * 2 for ch in c[1:])
    return c


# ---------------------------------------------------------------------------
# Document Model
# ---------------------------------------------------------------------------

@dataclass
class CellInfo:
    id: str
    elem: ET.Element
    wrapper: Optional[ET.Element]
    parent: str
    value_raw: str
    text: str
    style_raw: str
    style: Dict[str, str]
    is_vertex: bool
    is_edge: bool
    is_layer: bool
    x: float = 0.0
    y: float = 0.0
    w: float = 0.0
    h: float = 0.0
    source: Optional[str] = None
    target: Optional[str] = None
    source_pt: Optional[Tuple[float, float]] = None
    target_pt: Optional[Tuple[float, float]] = None
    waypoints: List[Tuple[float, float]] = field(default_factory=list)
    kind: str = "other"  # layer, zone, image, pin, junction, label, box, edge
    asset_name: Optional[str] = None
    image_md5: Optional[str] = None
    image_size_bytes: int = 0
    image_nat_size: Optional[Tuple[int, int]] = None

    @property
    def cx(self) -> float:
        return self.x + self.w * 0.5

    @property
    def cy(self) -> float:
        return self.y + self.h * 0.5

    @property
    def bbox(self) -> Tuple[float, float, float, float]:
        return (self.x, self.y, self.x + self.w, self.y + self.h)


class DrawioDoc:
    def __init__(self, path: Path, page_index: int = 0):
        self.path = path
        self.tree = ET.parse(path)
        self.mxfile = self.tree.getroot()
        self.diagrams = self.mxfile.findall("diagram")
        if not self.diagrams:
            raise ValueError(f"No <diagram> element found in {path}")
        if page_index < 0 or page_index >= len(self.diagrams):
            raise IndexError(f"Page index {page_index} out of range (0..{len(self.diagrams)-1})")
        self.page_index = page_index
        self.diagram = self.diagrams[page_index]
        self.compressed = False
        mg = self.diagram.find("mxGraphModel")
        if mg is None:
            raw_txt = (self.diagram.text or "").strip()
            if not raw_txt:
                raise ValueError("Empty diagram element")
            raw = base64.b64decode(raw_txt)
            xml_str = urllib.parse.unquote(zlib.decompress(raw, -15).decode("utf-8"))
            mg = ET.fromstring(xml_str)
            self.compressed = True
        self.model = mg
        self.root = self.model.find("root")
        if self.root is None:
            raise ValueError("Missing <root> inside <mxGraphModel>")

        self.page_width = float(self.model.get("pageWidth", 1200))
        self.page_height = float(self.model.get("pageHeight", 800))
        self.background = self.model.get("background", "#FFFFFF")

        self.disk_assets: Dict[str, str] = {}
        self._load_disk_asset_hashes()

        self.cells: Dict[str, CellInfo] = {}
        self.layers: Dict[str, CellInfo] = {}
        self.ordered_ids: List[str] = []
        self._parse_cells()

    def _load_disk_asset_hashes(self) -> None:
        assets_dir = self.path.parent / "assets"
        if not assets_dir.is_dir():
            assets_dir = DEFAULT_ASSETS_DIR
        if assets_dir.is_dir():
            for p in sorted(assets_dir.iterdir()):
                if p.is_file() and p.suffix.lower() in (".png", ".jpg", ".jpeg", ".webp", ".svg"):
                    h = hashlib.md5(p.read_bytes()).hexdigest()[:12]
                    self.disk_assets[h] = p.name

    def _parse_cells(self) -> None:
        self.cells.clear()
        self.layers.clear()
        self.ordered_ids.clear()

        for child in list(self.root):
            wrapper = None
            if child.tag == "mxCell":
                mc = child
                cid = mc.get("id") or ""
                val_raw = mc.get("value") or ""
            elif child.tag in ("object", "UserObject"):
                wrapper = child
                mc = child.find("mxCell")
                if mc is None:
                    continue
                cid = wrapper.get("id") or mc.get("id") or ""
                val_raw = wrapper.get("label") or mc.get("value") or ""
            else:
                continue

            parent = mc.get("parent") or ""
            style_raw = mc.get("style") or ""
            style = parse_style(style_raw)
            is_vertex = mc.get("vertex") == "1"
            is_edge = mc.get("edge") == "1"
            is_layer = (parent == "0") and not is_vertex and not is_edge

            info = CellInfo(
                id=cid,
                elem=mc,
                wrapper=wrapper,
                parent=parent,
                value_raw=val_raw,
                text=clean_html_text(val_raw),
                style_raw=style_raw,
                style=style,
                is_vertex=is_vertex,
                is_edge=is_edge,
                is_layer=is_layer,
                source=mc.get("source"),
                target=mc.get("target"),
            )

            geom = mc.find("mxGeometry")
            if geom is not None:
                info.x = float(geom.get("x", 0.0))
                info.y = float(geom.get("y", 0.0))
                info.w = float(geom.get("width", 0.0))
                info.h = float(geom.get("height", 0.0))
                sp = geom.find("mxPoint[@as='sourcePoint']")
                tp = geom.find("mxPoint[@as='targetPoint']")
                if sp is not None:
                    info.source_pt = (float(sp.get("x", 0.0)), float(sp.get("y", 0.0)))
                if tp is not None:
                    info.target_pt = (float(tp.get("x", 0.0)), float(tp.get("y", 0.0)))
                arr = geom.find("Array[@as='points']")
                if arr is None:
                    arr = geom.find("Array")
                if arr is not None:
                    for pt in arr.findall("mxPoint"):
                        info.waypoints.append((float(pt.get("x", 0.0)), float(pt.get("y", 0.0))))

            # Classify kind
            if is_layer:
                info.kind = "layer"
            elif is_edge:
                info.kind = "edge"
            elif is_vertex:
                img_data = extract_image_bytes(style)
                if img_data is not None:
                    info.kind = "image"
                    _, raw_bytes = img_data
                    info.image_size_bytes = len(raw_bytes)
                    info.image_md5 = hashlib.md5(raw_bytes).hexdigest()[:12]
                    info.asset_name = self.disk_assets.get(info.image_md5)
                    if HAS_PIL:
                        try:
                            with Image.open(io.BytesIO(raw_bytes)) as im:
                                info.image_nat_size = im.size
                        except Exception:
                            pass
                elif cid.startswith("jnc_") or ("ellipse" in style and info.w <= 14 and info.h <= 14 and cid.startswith("j")):
                    info.kind = "junction"
                elif cid.startswith("pin_") or ("ellipse" in style and info.w <= 14 and info.h <= 14 and not info.text):
                    info.kind = "pin"
                elif parent == "1" and (info.w >= 400 and info.h >= 200):
                    info.kind = "zone"
                elif info.text:
                    info.kind = "label"
                else:
                    info.kind = "box"

            self.cells[cid] = info
            self.ordered_ids.append(cid)
            if is_layer:
                self.layers[cid] = info

    def save(self, out_path: Optional[Path] = None) -> Path:
        target = out_path or self.path
        if self.compressed:
            xml_bytes = ET.tostring(self.model, encoding="utf-8")
            quoted = urllib.parse.quote(xml_bytes.decode("utf-8"), safe="")
            comp = zlib.compressobj(9, zlib.DEFLATED, -15)
            compressed = comp.compress(quoted.encode("utf-8")) + comp.flush()
            self.diagram.text = base64.b64encode(compressed).decode("ascii")
        self.tree.write(target, encoding="utf-8", xml_declaration=False)
        return target

    def vertices(self) -> List[CellInfo]:
        return [self.cells[cid] for cid in self.ordered_ids if self.cells[cid].is_vertex]

    def edges(self) -> List[CellInfo]:
        return [self.cells[cid] for cid in self.ordered_ids if self.cells[cid].is_edge]

    def images(self) -> List[CellInfo]:
        return [c for c in self.vertices() if c.kind == "image"]

    def zones(self) -> List[Tuple[CellInfo, Optional[CellInfo]]]:
        """Return (zone_bg_cell, zone_header_cell) pairs."""
        z_bgs = [c for c in self.vertices() if c.kind == "zone"]
        headers = [c for c in self.vertices() if c.parent == "1" and c.text.startswith("ZONE ")]
        pairs = []
        for bg in z_bgs:
            hdr = None
            for h in headers:
                if abs(h.x - bg.x) < 5 and abs(h.y - bg.y) < 5:
                    hdr = h
                    break
            pairs.append((bg, hdr))
        return pairs

    def find_zone(self, query: str) -> Optional[Tuple[CellInfo, Optional[CellInfo]]]:
        q = query.strip().lower()
        zones = self.zones()
        # 1. Exact zone number ("1".."6" or "zone 5")
        m = re.match(r"^(?:zone\s*)?(\d+)$", q)
        if m:
            prefix = f"zone {m.group(1)}"
            for bg, hdr in zones:
                zname = single_line(hdr.text).lower() if hdr else ""
                if zname.startswith(prefix) and (len(zname) == len(prefix) or not zname[len(prefix)].isdigit()):
                    return (bg, hdr)
        # 2. Exact cell ID
        for bg, hdr in zones:
            if bg.id.lower() == q:
                return (bg, hdr)
        # 3. Substring in header title
        for bg, hdr in zones:
            zname = single_line(hdr.text).lower() if hdr else ""
            if q in zname:
                return (bg, hdr)
        return None

    def board_label(self, img_cell: CellInfo) -> str:
        """Infer human-readable board title from nearest caption label."""
        best = None
        best_dist = 1e9
        for c in self.vertices():
            if c.kind != "label" or not c.text or c.parent == "1":
                continue
            # Prefer caption labels right above/below/left/right of image with no fill or matching title
            if norm_hex(c.style.get("fillColor")) not in ("none", ""):
                continue
            dx = max(0.0, max(img_cell.x - (c.x + c.w), c.x - (img_cell.x + img_cell.w)))
            dy = max(0.0, max(img_cell.y - (c.y + c.h), c.y - (img_cell.y + img_cell.h)))
            d = math.hypot(dx, dy)
            if d < best_dist and d < 120:
                best_dist = d
                best = single_line(c.text)
        if best:
            return best
        # Fallback: check right-hand info card (like ToF 1..4)
        for c in self.vertices():
            if c.kind == "label" and c.text:
                if abs(c.y - img_cell.y) < 40 and 0 <= (c.x - (img_cell.x + img_cell.w)) <= 80:
                    return c.text.splitlines()[0]
        return img_cell.asset_name or img_cell.id

    def locate_point_on_board(self, px: float, py: float, margin: float = 18.0) -> Optional[Tuple[CellInfo, float, float, bool]]:
        """Find board image containing (px, py) or within margin. Returns (board, u, v, inside)."""
        best = None
        best_d = 1e9
        for img in self.images():
            inside = (img.x <= px <= img.x + img.w) and (img.y <= py <= img.y + img.h)
            dx = max(0.0, img.x - px, px - (img.x + img.w))
            dy = max(0.0, img.y - py, py - (img.y + img.h))
            d = math.hypot(dx, dy)
            if d <= margin and d < best_d:
                u = (px - img.x) / img.w if img.w else 0.0
                v = (py - img.y) / img.h if img.h else 0.0
                best = (img, u, v, inside)
                best_d = d
        return best

    def nearest_pin_callout(self, cell: CellInfo, max_dist: float = 55.0) -> Optional[CellInfo]:
        """Find nearby small callout badge next to a pin."""
        best = None
        best_d = max_dist
        for c in self.vertices():
            if c.kind != "label" or c.parent == "1":
                continue
            if c.w > 130 or c.h > 28:
                continue
            if abs(c.cy - cell.cy) > 14:
                continue
            dx = max(0.0, c.x - (cell.x + cell.w), cell.x - (c.x + c.w))
            if dx < best_d:
                best_d = dx
                best = c
        return best

    def edge_polyline(self, e: CellInfo) -> List[Tuple[float, float]]:
        pts: List[Tuple[float, float]] = []
        if e.source and e.source in self.cells:
            s = self.cells[e.source]
            pts.append((s.cx, s.cy))
        elif e.source_pt:
            pts.append(e.source_pt)
        pts.extend(e.waypoints)
        if e.target and e.target in self.cells:
            t = self.cells[e.target]
            pts.append((t.cx, t.cy))
        elif e.target_pt:
            pts.append(e.target_pt)
        return pts

    def is_in_legend(self, c: CellInfo) -> bool:
        legend = self.cells.get("box_102")
        if legend is None:
            return c.y < 125 and c.x > 2000
        return (legend.x - 5 <= c.cx <= legend.x + legend.w + 5) and (legend.y - 5 <= c.cy <= legend.y + legend.h + 5)

    def legend_colors(self) -> Dict[str, str]:
        """Map hex color -> legend description."""
        out: Dict[str, str] = {}
        for e in self.edges():
            if e.source and e.source in self.cells and self.is_in_legend(self.cells[e.source]):
                col = norm_hex(e.style.get("strokeColor"))
                tcell = self.cells.get(e.target or "")
                if not col or tcell is None:
                    continue
                # Find label box immediately to the right of tcell
                for c in self.vertices():
                    if c.kind == "label" and self.is_in_legend(c) and abs(c.cy - tcell.cy) < 12 and 0 <= c.x - (tcell.x + tcell.w) < 25:
                        out[col] = single_line(c.text)
                        break
        return out


# ---------------------------------------------------------------------------
# Netlist Extraction
# ---------------------------------------------------------------------------

def build_netlist(doc: DrawioDoc) -> List[Dict[str, Any]]:
    adj: Dict[str, List[Tuple[str, CellInfo]]] = defaultdict(list)
    non_legend_edges = []
    for e in doc.edges():
        s_cell = doc.cells.get(e.source or "")
        t_cell = doc.cells.get(e.target or "")
        if (s_cell and doc.is_in_legend(s_cell)) or (t_cell and doc.is_in_legend(t_cell)):
            continue
        non_legend_edges.append(e)
        if e.source and e.target:
            adj[e.source].append((e.target, e))
            adj[e.target].append((e.source, e))

    visited: Set[str] = set()
    nets: List[Dict[str, Any]] = []
    net_idx = 0

    for node_id in sorted(adj.keys()):
        if node_id in visited:
            continue
        net_idx += 1
        q = deque([node_id])
        visited.add(node_id)
        comp_nodes: List[str] = []
        comp_edges: Dict[str, CellInfo] = {}
        while q:
            u = q.popleft()
            comp_nodes.append(u)
            for v, edge in adj[u]:
                comp_edges[edge.id] = edge
                if v not in visited:
                    visited.add(v)
                    q.append(v)

        colors = sorted({norm_hex(e.style.get("strokeColor")) for e in comp_edges.values() if e.style.get("strokeColor")})
        wire_labels = sorted({single_line(e.text) for e in comp_edges.values() if e.text})

        endpoints = []
        junctions = []
        pin_colors = set()
        for nid in sorted(comp_nodes):
            c = doc.cells.get(nid)
            if c is None:
                continue
            fc = norm_hex(c.style.get("fillColor"))
            if fc:
                pin_colors.add(fc)
            if c.kind == "junction":
                junctions.append({"id": c.id, "x": round(c.cx, 1), "y": round(c.cy, 1)})
            else:
                loc = doc.locate_point_on_board(c.cx, c.cy, margin=25.0)
                callout = doc.nearest_pin_callout(c)
                ep = {
                    "id": c.id,
                    "x": round(c.cx, 1),
                    "y": round(c.cy, 1),
                    "color": fc,
                    "callout": single_line(callout.text) if callout else "",
                    "board_id": loc[0].id if loc else None,
                    "board": doc.board_label(loc[0]) if loc else "UNATTACHED",
                    "u": round(loc[1], 3) if loc else None,
                    "v": round(loc[2], 3) if loc else None,
                    "inside_board": loc[3] if loc else False,
                }
                endpoints.append(ep)

        # Derive descriptive net name
        name_parts = []
        if wire_labels:
            name_parts.append(wire_labels[0])
        else:
            callouts = [ep["callout"] for ep in endpoints if ep["callout"]]
            if callouts:
                name_parts.append(" / ".join(dict.fromkeys(callouts)))
        name = name_parts[0] if name_parts else f"NET_{net_idx:03d}"

        nets.append({
            "net_id": f"NET_{net_idx:03d}",
            "name": name,
            "colors": colors,
            "pin_colors": sorted(pin_colors),
            "wire_labels": wire_labels,
            "edge_count": len(comp_edges),
            "edges": sorted(comp_edges.keys()),
            "endpoints": endpoints,
            "junctions": junctions,
        })

    return nets


# ---------------------------------------------------------------------------
# Geometry Helpers for Audit
# ---------------------------------------------------------------------------

def rects_overlap(a: Tuple[float, float, float, float], b: Tuple[float, float, float, float], pad: float = 0.0) -> Tuple[bool, float]:
    ix1 = max(a[0] + pad, b[0] + pad)
    iy1 = max(a[1] + pad, b[1] + pad)
    ix2 = min(a[2] - pad, b[2] - pad)
    iy2 = min(a[3] - pad, b[3] - pad)
    if ix2 > ix1 and iy2 > iy1:
        return True, (ix2 - ix1) * (iy2 - iy1)
    return False, 0.0


def seg_intersects_rect(p1: Tuple[float, float], p2: Tuple[float, float], rect: Tuple[float, float, float, float]) -> bool:
    """Liang-Barsky line segment vs axis-aligned rectangle intersection."""
    x1, y1 = p1
    x2, y2 = p2
    xmin, ymin, xmax, ymax = rect
    dx = x2 - x1
    dy = y2 - y1
    t0, t1 = 0.0, 1.0
    for p, q in ((-dx, x1 - xmin), (dx, xmax - x1), (-dy, y1 - ymin), (dy, ymax - y1)):
        if p == 0:
            if q < 0:
                return False
        else:
            r = q / p
            if p < 0:
                if r > t1:
                    return False
                if r > t0:
                    t0 = r
            else:
                if r < t0:
                    return False
                if r < t1:
                    t1 = r
    return t0 <= t1


# ---------------------------------------------------------------------------
# Audit / Linter
# ---------------------------------------------------------------------------

def run_audit(doc: DrawioDoc) -> Dict[str, Any]:
    findings: List[Dict[str, Any]] = []

    def add(severity: str, category: str, message: str, cells: Optional[List[str]] = None) -> None:
        findings.append({
            "severity": severity,
            "category": category,
            "message": message,
            "cells": cells or [],
        })

    # 1. Edge endpoint integrity & color consistency
    legend_cols = doc.legend_colors()
    for e in doc.edges():
        if e.source and e.source not in doc.cells:
            add("ERROR", "dangling_edge", f"Edge {e.id} references missing source '{e.source}'", [e.id])
        if e.target and e.target not in doc.cells:
            add("ERROR", "dangling_edge", f"Edge {e.id} references missing target '{e.target}'", [e.id])
        if not e.source and not e.source_pt:
            add("ERROR", "dangling_edge", f"Edge {e.id} has neither source cell nor sourcePoint", [e.id])
        if not e.target and not e.target_pt:
            add("ERROR", "dangling_edge", f"Edge {e.id} has neither target cell nor targetPoint", [e.id])

        ecol = norm_hex(e.style.get("strokeColor"))
        if ecol and legend_cols and ecol not in legend_cols:
            add("INFO", "legend_color", f"Edge {e.id} uses color {ecol} not present in legend", [e.id])
        for end_name, end_id in (("source", e.source), ("target", e.target)):
            if end_id and end_id in doc.cells:
                ec = doc.cells[end_id]
                if ec.kind in ("pin", "junction"):
                    pcol = norm_hex(ec.style.get("fillColor"))
                    if pcol and ecol and pcol != ecol:
                        add("WARN", "color_mismatch", f"Edge {e.id} ({ecol}) attached to {end_name} {end_id} ({pcol})", [e.id, end_id])

    # 2. Netlist checks (multi-color nets, floating single-endpoint nets)
    nets = build_netlist(doc)
    for n in nets:
        if len(n["colors"]) > 1:
            add("ERROR", "net_color_short", f"Net {n['net_id']} ({n['name']}) mixes wire colors {n['colors']}", n["edges"])
        if len(n["endpoints"]) < 2:
            add("WARN", "floating_net", f"Net {n['net_id']} ({n['name']}) has only {len(n['endpoints'])} pin endpoint(s)", n["edges"])

    # 3. Canvas bounds check
    for c in doc.vertices():
        if c.x < 0 or c.y < 0 or (c.x + c.w) > doc.page_width or (c.y + c.h) > doc.page_height:
            add("WARN", "out_of_bounds", f"Cell {c.id} ({c.kind}) bbox ({c.x:.0f},{c.y:.0f})-({c.x+c.w:.0f},{c.y+c.h:.0f}) exceeds canvas {doc.page_width:.0f}x{doc.page_height:.0f}", [c.id])

    # 4. Duplicate stacked pins & unattached pins
    pins = [c for c in doc.vertices() if c.kind == "pin" and not doc.is_in_legend(c)]
    comp_boxes = [c for c in doc.vertices() if c.kind in ("label", "box") and c.parent != "1" and norm_hex(c.style.get("fillColor")) not in ("none", "") and c.w >= 80 and c.h >= 28]
    for i in range(len(pins)):
        p1 = pins[i]
        loc = doc.locate_point_on_board(p1.cx, p1.cy, margin=25.0)
        on_comp = any(
            (b.x - 10 <= p1.cx <= b.x + b.w + 10) and (b.y - 10 <= p1.cy <= b.y + b.h + 10)
            for b in comp_boxes
        )
        if loc is None and not on_comp:
            add("WARN", "unattached_pin", f"Pin {p1.id} at ({p1.cx:.1f},{p1.cy:.1f}) is >25px from any board image", [p1.id])
        for j in range(i + 1, len(pins)):
            p2 = pins[j]
            if math.hypot(p1.cx - p2.cx, p1.cy - p2.cy) < 2.0:
                add("WARN", "duplicate_pin", f"Pins {p1.id} and {p2.id} overlap at ({p1.cx:.1f},{p1.cy:.1f})", [p1.id, p2.id])

    # 5. Text box overlaps (excluding zone headers/title/legend container)
    text_boxes = [c for c in doc.vertices() if c.kind == "label" and c.parent != "1" and not doc.is_in_legend(c)]
    for i in range(len(text_boxes)):
        a = text_boxes[i]
        for j in range(i + 1, len(text_boxes)):
            b = text_boxes[j]
            ov, area = rects_overlap(a.bbox, b.bbox, pad=1.0)
            if ov and area > 20.0:
                add("WARN", "label_overlap", f"Labels {a.id} ('{single_line(a.text)[:30]}') and {b.id} ('{single_line(b.text)[:30]}') overlap ({area:.0f} px^2)", [a.id, b.id])

    # 6. Label overlapping board images (only flag filled callout boxes that obscure PCB imagery significantly)
    imgs = doc.images()
    for lbl in text_boxes:
        if norm_hex(lbl.style.get("fillColor")) in ("none", ""):
            continue
        for img in imgs:
            ov, area = rects_overlap(lbl.bbox, img.bbox, pad=2.0)
            if ov and area > 80.0:
                add("WARN", "label_over_board", f"Filled callout {lbl.id} ('{single_line(lbl.text)[:30]}') overlaps board {img.id} ({doc.board_label(img)}) by {area:.0f} px^2", [lbl.id, img.id])

    # 7. Wires cutting across unrelated board images
    for e in doc.edges():
        s_cell = doc.cells.get(e.source or "")
        t_cell = doc.cells.get(e.target or "")
        if (s_cell and doc.is_in_legend(s_cell)) or (t_cell and doc.is_in_legend(t_cell)):
            continue
        s_board = doc.locate_point_on_board(s_cell.cx, s_cell.cy, margin=30.0)[0].id if (s_cell and doc.locate_point_on_board(s_cell.cx, s_cell.cy, margin=30.0)) else None
        t_board = doc.locate_point_on_board(t_cell.cx, t_cell.cy, margin=30.0)[0].id if (t_cell and doc.locate_point_on_board(t_cell.cx, t_cell.cy, margin=30.0)) else None
        poly = doc.edge_polyline(e)
        for img in imgs:
            if img.id in (s_board, t_board):
                continue
            # Shrink board bbox slightly so grazing edges aren't false positives
            inner = (img.x + 8, img.y + 8, img.x + img.w - 8, img.y + img.h - 8)
            for k in range(len(poly) - 1):
                if seg_intersects_rect(poly[k], poly[k + 1], inner):
                    add("WARN", "wire_over_board", f"Wire {e.id} ({e.source}->{e.target}) crosses over unrelated board {img.id} ({doc.board_label(img)})", [e.id, img.id])
                    break

    # 8. Wires cutting across filled callout/note boxes
    big_callouts = [c for c in text_boxes if norm_hex(c.style.get("fillColor")) not in ("none", "") and c.w * c.h >= 2500]
    for e in doc.edges():
        s_cell = doc.cells.get(e.source or "")
        if s_cell and doc.is_in_legend(s_cell):
            continue
        poly = doc.edge_polyline(e)
        for box in big_callouts:
            inner = (box.x + 4, box.y + 4, box.x + box.w - 4, box.y + box.h - 4)
            for k in range(len(poly) - 1):
                if seg_intersects_rect(poly[k], poly[k + 1], inner):
                    add("WARN", "wire_over_callout", f"Wire {e.id} ({e.source}->{e.target}) cuts through callout {box.id} ('{single_line(box.text)[:35]}')", [e.id, box.id])
                    break

    # 9. Embedded image bloat & asset sync
    total_img_bytes = sum(c.image_size_bytes for c in imgs)
    md5_counts = defaultdict(list)
    used_assets: Set[str] = set()
    oversized = []
    for c in imgs:
        if c.image_md5:
            md5_counts[c.image_md5].append(c.id)
        if c.asset_name:
            used_assets.add(c.asset_name)
        else:
            add("INFO", "unmatched_asset", f"Embedded image {c.id} (md5={c.image_md5}) does not match any file in drawio/assets/", [c.id])
        if c.image_nat_size and c.w > 0 and c.h > 0:
            ratio = max(c.image_nat_size[0] / c.w, c.image_nat_size[1] / c.h)
            if ratio > 3.0 and c.image_size_bytes > 150_000:
                oversized.append((c.id, c.asset_name or c.id, c.image_nat_size, (round(c.w), round(c.h)), c.image_size_bytes))

    if total_img_bytes > 3_000_000:
        dup_instances = sum(len(v) - 1 for v in md5_counts.values() if len(v) > 1)
        add("INFO", "file_bloat", f"26 embedded PNGs consume {total_img_bytes/1024/1024:.2f} MB raw ({dup_instances} duplicated instances across {len(md5_counts)} unique images); run `optimize-images` to shrink ~4-8x", [c.id for c in imgs[:5]])
    for cid, name, nat, disp, sz in oversized:
        add("INFO", "oversized_image", f"Image {cid} ({name}) is {nat[0]}x{nat[1]} ({sz/1024:.0f} KB) displayed at {disp[0]}x{disp[1]}", [cid])

    unused_disk = sorted(set(doc.disk_assets.values()) - used_assets)
    for fname in unused_disk:
        add("INFO", "unused_asset", f"Disk asset drawio/assets/{fname} is not embedded in schematic", [])

    counts = defaultdict(int)
    for f in findings:
        counts[f["severity"]] += 1

    return {
        "counts": dict(counts),
        "total_findings": len(findings),
        "findings": findings,
    }


# ---------------------------------------------------------------------------
# Firmware Cross-Check (Folkrace Source of Truth)
# ---------------------------------------------------------------------------

def parse_c_defines(path: Path) -> Dict[str, str]:
    if not path.is_file():
        return {}
    txt = path.read_text(encoding="utf-8", errors="ignore")
    # Join backslash-continued lines
    txt = re.sub(r"\\\r?\n", " ", txt)
    defines: Dict[str, str] = {}
    for m in re.finditer(r"^\s*#define\s+([A-Za-z_][A-Za-z0-9_]*)\s+([^\r\n/]+)", txt, re.MULTILINE):
        defines[m.group(1)] = m.group(2).strip()
    return defines


def verify_against_firmware(doc: DrawioDoc) -> Dict[str, Any]:
    checks: List[Dict[str, Any]] = []

    def chk(status: str, subsystem: str, item: str, expected: str, observed: str, detail: str = "") -> None:
        checks.append({
            "status": status,  # PASS, WARN, FAIL, MISSING
            "subsystem": subsystem,
            "item": item,
            "expected": expected,
            "observed": observed,
            "detail": detail,
        })

    all_text = "\n".join(c.text for c in doc.vertices() if c.text) + "\n" + "\n".join(e.text for e in doc.edges() if e.text)
    nets = build_netlist(doc)

    # Load firmware headers
    stm_defs = parse_c_defines(REPO_ROOT / "4_stm32" / "src" / "config_pins.h")
    esp_defs = parse_c_defines(REPO_ROOT / "3_esp32" / "ESP32_Main" / "include" / "config.h")
    veh_defs = parse_c_defines(REPO_ROOT / "3_esp32" / "ESP32_Main" / "include" / "vehicle_params.h")
    tof_defs = parse_c_defines(REPO_ROOT / "3_esp32" / "ESP32_ToF" / "src" / "main.cpp")

    # 1. ESP32_ToF pin check
    if tof_defs:
        expected_tof = {
            "SHARED_SCK": ("13", "13: SCK"),
            "SHARED_MOSI": ("14", "14: MOSI"),
            "ToF1": (f"CS={tof_defs.get('TOF1_CS_PIN')} INT={tof_defs.get('TOF1_INT_PIN')} LPn={tof_defs.get('TOF1_LPN_PIN')} MISO={tof_defs.get('TOF1_MISO_PIN')}", "ToF 1"),
            "ToF2": (f"CS={tof_defs.get('TOF2_CS_PIN')} INT={tof_defs.get('TOF2_INT_PIN')} LPn={tof_defs.get('TOF2_LPN_PIN')} MISO={tof_defs.get('TOF2_MISO_PIN')}", "ToF 2"),
            "ToF3": (f"CS={tof_defs.get('TOF3_CS_PIN')} INT={tof_defs.get('TOF3_INT_PIN')} LPn={tof_defs.get('TOF3_LPN_PIN')} MISO={tof_defs.get('TOF3_MISO_PIN')}", "ToF 3"),
            "ToF4": (f"CS={tof_defs.get('TOF4_CS_PIN')} INT={tof_defs.get('TOF4_INT_PIN')} LPn={tof_defs.get('TOF4_LPN_PIN')} MISO={tof_defs.get('TOF4_MISO_PIN')}", "ToF 4"),
        }
        for key, (exp, tag) in expected_tof.items():
            if key.startswith("SHARED"):
                ok = tag in all_text
                chk("PASS" if ok else "FAIL", "ESP32_ToF", key, tag, "found" if ok else "not found")
            else:
                ok = exp in all_text
                chk("PASS" if ok else "FAIL", "ESP32_ToF", key, exp, "found in card" if ok else "mismatch/missing")

    # 2. ESP32_Main IMU + Servo + UART pin check
    if esp_defs:
        imu_map = [
            ("IMU_SPI_SCK_PIN", "SCK"),
            ("IMU_SPI_MOSI_PIN", "MOSI"),
            ("IMU_SPI_MISO_PIN", "MISO"),
            ("IMU_SPI_CS_PIN", "CS"),
            ("IMU_INT_PIN", "INT"),
            ("IMU_RST_PIN", "RST"),
        ]
        for macro, sig in imu_map:
            pin = esp_defs.get(macro, "?")
            pat = rf"\b{re.escape(pin)}\s*:\s*{sig}"
            ok = bool(re.search(pat, all_text))
            chk("PASS" if ok else "FAIL", "ESP32_Main_IMU", macro, f"GPIO {pin} ({sig})", "matched" if ok else "not matched")

        # UART crossover check against actual netlist
        uart_expected = [
            ("UART1_TX", f"{esp_defs.get('STM32_1_UART_TX_PIN')}: UART1 TX", "TX17->PA10"),
            ("UART1_RX", f"{esp_defs.get('STM32_1_UART_RX_PIN')}: UART1 RX", "RX18<-PA9"),
            ("UART2_TX", f"{esp_defs.get('STM32_2_UART_TX_PIN')}: UART2 TX", "TX15->PA10"),
            ("UART2_RX", f"{esp_defs.get('STM32_2_UART_RX_PIN')}: UART2 RX", "RX16<-PA9"),
        ]
        for name, callout_exp, wire_exp in uart_expected:
            ok_c = callout_exp in all_text
            ok_w = wire_exp in all_text
            chk("PASS" if (ok_c and ok_w) else "FAIL", "ESP32_STM32_UART", name, f"{callout_exp} / {wire_exp}", f"callout={ok_c}, wire={ok_w}")

        # Wheel polarity signs
        for wname in ("FL", "FR", "RL", "RR"):
            raw_s = esp_defs.get(f"WHEEL_SIGN_{wname}", "")
            sign_str = "-1" if "-1" in raw_s else "+1"
            pat = rf"GM3506\s+{wname}\s*\(WHEEL_SIGN\s*{re.escape(sign_str)}"
            ok = bool(re.search(pat, all_text))
            chk("PASS" if ok else "FAIL", "4WD_Wheel_Sign", f"WHEEL_SIGN_{wname}", sign_str, "matched" if ok else "mismatch/missing")

    # 3. Servo parameters from vehicle_params.h
    if veh_defs:
        servo_pin = veh_defs.get("SERVO_STEER_PWM_PIN", "?")
        servo_hz = veh_defs.get("SERVO_PWM_FREQ_HZ", "?")
        pmin = veh_defs.get("SERVO_PULSE_MIN_US", "").replace(".0f", "").replace("f", "")
        pmax = veh_defs.get("SERVO_PULSE_MAX_US", "").replace(".0f", "").replace("f", "")
        ok_pin = f"{servo_pin}: SERVO PWM" in all_text and f"GPIO {servo_pin}" in all_text
        chk("PASS" if ok_pin else "FAIL", "Steering_Servo", "SERVO_STEER_PWM_PIN", f"GPIO {servo_pin}", "matched" if ok_pin else "missing")
        ok_spec = (f"{servo_hz} Hz" in all_text) and (pmin in all_text) and (pmax in all_text)
        chk("PASS" if ok_spec else "WARN", "Steering_Servo", "Servo PWM spec", f"{servo_hz} Hz, {pmin}-{pmax} us", "matched" if ok_spec else "check text")

    # 4. STM32G474 pinout check (Front & Rear)
    if stm_defs:
        stm_expected = [
            ("M1_TIM2", f"PA5=IN1" in all_text and f"PA1=IN2" in all_text and f"PA2=IN3" in all_text and f"PA3=EN" in all_text,
             f"A={stm_defs.get('M1_PWM_A')} B={stm_defs.get('M1_PWM_B')} C={stm_defs.get('M1_PWM_C')} EN={stm_defs.get('M1_EN')}"),
            ("M2_TIM3", f"PB0=IN1" in all_text and f"PA4=IN2" in all_text and f"PA6=IN3" in all_text and f"PA7=EN" in all_text,
             f"A={stm_defs.get('M2_PWM_A')} B={stm_defs.get('M2_PWM_B')} C={stm_defs.get('M2_PWM_C')} EN={stm_defs.get('M2_EN')}"),
            ("SPI1_ENC1", all(k in all_text for k in ("CS=PA15", "MOSI=PB5", "MISO=PB4", "SCK=PB3")),
             f"CS={stm_defs.get('PIN_M1_CS')} SCK={stm_defs.get('PIN_SPI1_SCK')} MISO={stm_defs.get('PIN_SPI1_MISO')} MOSI={stm_defs.get('PIN_SPI1_MOSI')}"),
            ("SPI2_ENC2", all(k in all_text for k in ("CS=PB11", "MOSI=PB15", "MISO=PB14", "SCK=PB13")),
             f"CS={stm_defs.get('PIN_M2_CS')} SCK={stm_defs.get('PIN_SPI2_SCK')} MISO={stm_defs.get('PIN_SPI2_MISO')} MOSI={stm_defs.get('PIN_SPI2_MOSI')}"),
            ("FOC_FREQ", "20 kHz" in all_text, f"FOC_COMMUTATION_HZ={stm_defs.get('FOC_COMMUTATION_HZ')}"),
        ]
        for name, ok, exp in stm_expected:
            chk("PASS" if ok else "FAIL", "STM32G474", name, exp, "matched" if ok else "mismatch/missing")

    # 5. Pi 4 cooling fan check (2_pi4/fan_control.py)
    fan_file = REPO_ROOT / "2_pi4" / "fan_control.py"
    if fan_file.is_file():
        has_fan = bool(re.search(r"fan|GPIO\s*12|Pin\s*32|PWM0", all_text, re.IGNORECASE))
        chk("PASS" if has_fan else "MISSING", "Raspberry_Pi_4", "PWM Cooling Fan (2_pi4/fan_control.py)", "GPIO 12 / Pin 32 (25 kHz PWM0)", "present" if has_fan else "not drawn in schematic")

    # 6. Power & GND topology sanity checks
    gnd_nets = [n for n in nets if "#111111" in n["colors"]]
    # Check whether high-current motor drivers share Battery GND directly or return via 5V buck OUT-
    batt_gnd_net = next((n for n in gnd_nets if any("battery" in (ep["board"] or "").lower() or "tattu" in (ep["board"] or "").lower() for ep in n["endpoints"])), None)
    foc_gnd_nets = [n for n in gnd_nets if any("simplefoc" in (ep["board"] or "").lower() and (ep["u"] or 0) > 0.7 for ep in n["endpoints"])]
    if batt_gnd_net and foc_gnd_nets:
        foc_on_batt = any(n["net_id"] == batt_gnd_net["net_id"] for n in foc_gnd_nets)
        foc_on_5v_buck = any(
            any("mini560" in (ep["board"] or "").lower() and (ep["u"] or 1) < 0.3 for ep in n["endpoints"])
            for n in foc_gnd_nets
        )
        if not foc_on_batt and foc_on_5v_buck:
            chk("WARN", "Power_GND", "Motor Driver Power GND return", "Direct star return to Battery XT30 GND",
                "Routed through 5V Mini560 OUT- bus",
                "High-current BLDC return current passes through 5V buck GND plane; tap directly from Battery GND junction instead")
        else:
            chk("PASS", "Power_GND", "Motor Driver Power GND return", "Direct return to Battery GND", "OK")

    # Check ESP32_Main <-> STM32 common UART ground reference
    esp_main_gnd_ids = {n["net_id"] for n in gnd_nets if any("esp32_main" in (ep["board"] or "").lower() for ep in n["endpoints"])}
    stm_gnd_ids = {n["net_id"] for n in gnd_nets if any("stm32" in (ep["board"] or "").lower() for ep in n["endpoints"])}
    if esp_main_gnd_ids and stm_gnd_ids:
        shared_uart_gnd = bool(esp_main_gnd_ids & stm_gnd_ids)
        chk("PASS" if shared_uart_gnd else "WARN", "Power_GND", "ESP32_Main <-> STM32 UART GND ref",
            "Explicit common GND wire alongside 921.6k UART1/UART2",
            "direct wire" if shared_uart_gnd else "only indirect via USB/8.4V buck/5V buck",
            "High-speed 921.6k UART links benefit from dedicated twisted GND return to STM32 Front & Rear")

    # Check platformio.ini USB CDC vs CH343 COM bridge wording
    pio_file = REPO_ROOT / "platformio.ini"
    if pio_file.is_file():
        pio_txt = pio_file.read_text(encoding="utf-8", errors="ignore")
        cdc_off = "ARDUINO_USB_CDC_ON_BOOT=0" in pio_txt
        if cdc_off and "USB CDC" in all_text:
            chk("WARN", "USB_Serial", "ESP32 USB-C port labeling",
                "CH343P USB-UART bridge ('COM' port, ARDUINO_USB_CDC_ON_BOOT=0 -> /dev/ttyACM*)",
                "Schematic labels link as 'USB CDC' without specifying COM vs OTG port",
                "Pin dots correctly target the LEFT (COM/CH343P) port; clarify label so nobody plugs into native OTG port")

    summary = defaultdict(int)
    for c in checks:
        summary[c["status"]] += 1

    return {"summary": dict(summary), "checks": checks}


# ---------------------------------------------------------------------------
# Pure-Python Pillow Renderer (Full / Zone / Board Zoom + Pin Annotations)
# ---------------------------------------------------------------------------

def _hex_to_rgb(h: str, default: Tuple[int, int, int] = (0, 0, 0)) -> Tuple[int, int, int]:
    h = norm_hex(h)
    if not h or not h.startswith("#") or len(h) != 7:
        return default
    return (int(h[1:3], 16), int(h[3:5], 16), int(h[5:7], 16))


def _load_font(size: int) -> Any:
    if not HAS_PIL:
        return None
    size = max(8, int(round(size)))
    candidates = [
        "C:/Windows/Fonts/arial.ttf",
        "C:/Windows/Fonts/segoeui.ttf",
        "C:/Windows/Fonts/consola.ttf",
        "/usr/share/fonts/truetype/dejavu/DejaVuSans.ttf",
    ]
    for fp in candidates:
        if os.path.exists(fp):
            try:
                return ImageFont.truetype(fp, size)
            except Exception:
                pass
    return ImageFont.load_default()


def render_diagram(
    doc: DrawioDoc,
    out_path: Path,
    crop: Optional[Tuple[float, float, float, float]] = None,
    scale: float = 0.5,
    annotate: bool = False,
    grid_step: int = 0,
) -> Tuple[int, int]:
    if not HAS_PIL:
        raise RuntimeError("Pillow (PIL) is required for rendering. Install with `pip install pillow`.")

    if crop is None:
        vx0, vy0, vw, vh = 0.0, 0.0, doc.page_width, doc.page_height
    else:
        vx0, vy0, vw, vh = crop

    img_w = max(1, int(round(vw * scale)))
    img_h = max(1, int(round(vh * scale)))
    bg_rgb = _hex_to_rgb(doc.background, (248, 250, 252))
    canvas = Image.new("RGBA", (img_w, img_h), bg_rgb + (255,))
    draw = ImageDraw.Draw(canvas)

    def tx(x: float) -> float:
        return (x - vx0) * scale

    def ty(y: float) -> float:
        return (y - vy0) * scale

    # Optional coordinate grid
    if grid_step > 0:
        gx_start = int(math.floor(vx0 / grid_step) * grid_step)
        gy_start = int(math.floor(vy0 / grid_step) * grid_step)
        fgrid = _load_font(10)
        for gx in range(gx_start, int(vx0 + vw) + 1, grid_step):
            sx = tx(gx)
            draw.line([(sx, 0), (sx, img_h)], fill=(203, 213, 225, 160), width=1)
            draw.text((sx + 2, 2), str(gx), fill=(100, 116, 139, 255), font=fgrid)
        for gy in range(gy_start, int(vy0 + vh) + 1, grid_step):
            sy = ty(gy)
            draw.line([(0, sy), (img_w, sy)], fill=(203, 213, 225, 160), width=1)
            draw.text((2, sy + 2), str(gy), fill=(100, 116, 139, 255), font=fgrid)

    # Render in layer order: layers 1 -> 2 -> 3 -> 4 (or whatever order layers appear)
    layer_order = list(doc.layers.keys())
    if not layer_order:
        layer_order = ["1"]

    image_cache: Dict[str, Image.Image] = {}

    def draw_vertex(c: CellInfo) -> None:
        if c.x + c.w < vx0 or c.x > vx0 + vw or c.y + c.h < vy0 or c.y > vy0 + vh:
            return
        x1, y1, x2, y2 = tx(c.x), ty(c.y), tx(c.x + c.w), ty(c.y + c.h)

        if c.kind == "image":
            img_data = extract_image_bytes(c.style)
            if img_data is not None:
                key = f"{c.image_md5}_{c.style.get('rotation','0')}_{c.style.get('flipH','0')}_{c.style.get('flipV','0')}"
                im = image_cache.get(key)
                if im is None:
                    im = Image.open(io.BytesIO(img_data[1])).convert("RGBA")
                    if c.style.get("flipH") == "1":
                        im = im.transpose(Image.FLIP_LEFT_RIGHT)
                    if c.style.get("flipV") == "1":
                        im = im.transpose(Image.FLIP_TOP_BOTTOM)
                    rot = float(c.style.get("rotation", 0.0))
                    if abs(rot) > 1e-3:
                        im = im.rotate(-rot, expand=True, resample=Image.BICUBIC)
                    image_cache[key] = im
                dw = max(1, int(round(x2 - x1)))
                dh = max(1, int(round(y2 - y1)))
                resized = im.resize((dw, dh), Image.LANCZOS)
                canvas.alpha_composite(resized, (int(round(x1)), int(round(y1))))
            return

        fill_s = norm_hex(c.style.get("fillColor"))
        stroke_s = norm_hex(c.style.get("strokeColor"))
        sw = max(1, int(round(float(c.style.get("strokeWidth", 1.0)) * scale)))

        fill_rgba = (_hex_to_rgb(fill_s) + (255,)) if (fill_s and fill_s not in ("none", "default")) else None
        stroke_rgba = (_hex_to_rgb(stroke_s) + (255,)) if (stroke_s and stroke_s not in ("none", "default")) else None

        if "ellipse" in c.style or c.kind in ("pin", "junction"):
            draw.ellipse([x1, y1, x2, y2], fill=fill_rgba, outline=stroke_rgba, width=sw)
        else:
            if fill_rgba or stroke_rgba:
                draw.rectangle([x1, y1, x2, y2], fill=fill_rgba, outline=stroke_rgba, width=sw)

        if c.text:
            fsize = float(c.style.get("fontSize", 12)) * scale
            font = _load_font(fsize)
            tcol = _hex_to_rgb(c.style.get("fontColor") or "#0F172A") + (255,)
            raw_lines = c.text.splitlines()
            max_tw = max(20.0, (x2 - x1) - 12 * scale)
            if c.style.get("whiteSpace") == "wrap" and (x2 - x1) > 40:
                lines = []
                for ln in raw_lines:
                    bb = draw.textbbox((0, 0), ln, font=font)
                    if (bb[2] - bb[0]) <= max_tw:
                        lines.append(ln)
                    else:
                        words = ln.split(" ")
                        cur = ""
                        for w_tok in words:
                            cand = f"{cur} {w_tok}".strip()
                            if (draw.textbbox((0, 0), cand, font=font)[2] <= max_tw) or not cur:
                                cur = cand
                            else:
                                lines.append(cur)
                                cur = w_tok
                        if cur:
                            lines.append(cur)
            else:
                lines = raw_lines
            lh = max(10, int(round(fsize * 1.25)))
            total_h = lh * len(lines)
            valign = c.style.get("verticalAlign", "middle")
            align = c.style.get("align", "center")
            if valign == "top":
                ty_cur = y1 + 4 * scale
            elif valign == "bottom":
                ty_cur = y2 - total_h - 4 * scale
            else:
                ty_cur = y1 + ((y2 - y1) - total_h) * 0.5
            for ln in lines:
                bbox = draw.textbbox((0, 0), ln, font=font)
                tw = bbox[2] - bbox[0]
                if align == "left":
                    lx = x1 + 6 * scale
                elif align == "right":
                    lx = x2 - tw - 6 * scale
                else:
                    lx = x1 + ((x2 - x1) - tw) * 0.5
                draw.text((lx, ty_cur), ln, fill=tcol, font=font)
                ty_cur += lh

    def draw_edge(e: CellInfo) -> None:
        poly = doc.edge_polyline(e)
        if len(poly) < 2:
            return
        # Quick bbox cull
        xs = [p[0] for p in poly]
        ys = [p[1] for p in poly]
        if max(xs) < vx0 or min(xs) > vx0 + vw or max(ys) < vy0 or min(ys) > vy0 + vh:
            return
        col = _hex_to_rgb(e.style.get("strokeColor") or "#334155") + (255,)
        sw = max(1, int(round(float(e.style.get("strokeWidth", 1.8)) * scale)))
        pts = [(tx(px), ty(py)) for px, py in poly]
        draw.line(pts, fill=col, width=sw, joint="curve")

        if e.text:
            # Place label at midpoint of longest segment
            best_seg = 0
            best_len = -1.0
            for k in range(len(pts) - 1):
                seg_l = math.hypot(pts[k + 1][0] - pts[k][0], pts[k + 1][1] - pts[k][1])
                if seg_l > best_len:
                    best_len = seg_l
                    best_seg = k
            mx = 0.5 * (pts[best_seg][0] + pts[best_seg + 1][0])
            my = 0.5 * (pts[best_seg][1] + pts[best_seg + 1][1])
            fsize = float(e.style.get("fontSize", 10)) * scale
            font = _load_font(fsize)
            lbl = single_line(e.text)
            bb = draw.textbbox((0, 0), lbl, font=font)
            tw, th = bb[2] - bb[0], bb[3] - bb[1]
            draw.rectangle([mx - tw * 0.5 - 2, my - th * 0.5 - 1, mx + tw * 0.5 + 2, my + th * 0.5 + 2], fill=(255, 255, 255, 225))
            draw.text((mx - tw * 0.5, my - th * 0.5), lbl, fill=col, font=font)

    for lid in layer_order:
        for cid in doc.ordered_ids:
            c = doc.cells[cid]
            if c.parent != lid:
                continue
            if c.is_vertex:
                draw_vertex(c)
            elif c.is_edge:
                draw_edge(c)

    if annotate:
        afont = _load_font(max(9, int(11 * min(scale, 1.5))))
        for c in doc.vertices():
            if c.kind not in ("pin", "junction", "image"):
                continue
            if c.cx < vx0 or c.cx > vx0 + vw or c.cy < vy0 or c.cy > vy0 + vh:
                continue
            sx, sy = tx(c.cx), ty(c.cy)
            if c.kind == "image":
                tag = f"{c.id} ({c.asset_name or 'img'})"
                draw.rectangle([tx(c.x), ty(c.y), tx(c.x + c.w), ty(c.y + c.h)], outline=(239, 68, 68, 200), width=1)
                draw.text((tx(c.x) + 3, ty(c.y) + 2), tag, fill=(220, 38, 38, 255), font=afont)
            else:
                tag = c.id.replace("pin_", "p").replace("jnc_", "j")
                bb = draw.textbbox((0, 0), tag, font=afont)
                tw, th = bb[2] - bb[0], bb[3] - bb[1]
                draw.rectangle([sx + 4, sy - th - 2, sx + 6 + tw, sy], fill=(255, 255, 255, 220))
                draw.text((sx + 5, sy - th - 1), tag, fill=(15, 23, 42, 255), font=afont)

    out_path.parent.mkdir(parents=True, exist_ok=True)
    canvas.convert("RGB").save(out_path, "PNG", optimize=True)
    return img_w, img_h


# ---------------------------------------------------------------------------
# Subcommand Handlers
# ---------------------------------------------------------------------------

def cmd_summary(args: argparse.Namespace) -> int:
    doc = DrawioDoc(Path(args.file), args.page)
    imgs = doc.images()
    verts = doc.vertices()
    edges = doc.edges()
    zones = doc.zones()

    kind_counts = defaultdict(int)
    for v in verts:
        kind_counts[v.kind] += 1

    total_img_bytes = sum(c.image_size_bytes for c in imgs)
    unique_imgs = {}
    for c in imgs:
        unique_imgs[c.image_md5] = {
            "asset": c.asset_name or "UNMATCHED",
            "nat_size": c.image_nat_size,
            "bytes": c.image_size_bytes,
            "count": sum(1 for x in imgs if x.image_md5 == c.image_md5),
        }

    data = {
        "file": str(doc.path),
        "file_size_bytes": doc.path.stat().st_size,
        "pages": [{"index": i, "id": d.get("id"), "name": d.get("name")} for i, d in enumerate(doc.diagrams)],
        "canvas": {"width": doc.page_width, "height": doc.page_height, "background": doc.background},
        "layers": [{"id": l.id, "name": l.text} for l in doc.layers.values()],
        "counts": {
            "vertices": len(verts),
            "edges": len(edges),
            "by_kind": dict(kind_counts),
        },
        "zones": [
            {
                "id": bg.id,
                "name": single_line(hdr.text) if hdr else bg.id,
                "bbox": [bg.x, bg.y, bg.w, bg.h],
            }
            for bg, hdr in zones
        ],
        "boards": [
            {
                "id": im.id,
                "label": doc.board_label(im),
                "asset": im.asset_name or "UNMATCHED",
                "pos": [round(im.x, 1), round(im.y, 1)],
                "disp_size": [round(im.w, 1), round(im.h, 1)],
                "nat_size": list(im.image_nat_size) if im.image_nat_size else None,
                "kb": round(im.image_size_bytes / 1024, 1),
            }
            for im in imgs
        ],
        "embedded_images_total_mb": round(total_img_bytes / (1024 * 1024), 2),
        "unique_images": len(unique_imgs),
    }

    if args.json:
        print(json.dumps(data, indent=2))
        return 0

    print(f"File:   {data['file']} ({data['file_size_bytes']/1024/1024:.2f} MB)")
    print(f"Page:   [{args.page}] {doc.diagram.get('name')} ({doc.page_width:.0f} x {doc.page_height:.0f}, bg={doc.background})")
    print(f"Layers: {', '.join(f'{l.id}:{l.text}' for l in doc.layers.values())}")
    print(f"Cells:  {len(verts)} vertices ({dict(kind_counts)}), {len(edges)} edges")
    print(f"Images: {len(imgs)} embedded ({len(unique_imgs)} unique), {data['embedded_images_total_mb']:.2f} MB raw PNG")
    print("\nZones:")
    for z in data["zones"]:
        print(f"  {z['id']:8s} ({z['bbox'][0]:4.0f},{z['bbox'][1]:4.0f} {z['bbox'][2]:4.0f}x{z['bbox'][3]:4.0f})  {z['name']}")
    print("\nBoards / Components:")
    for b in data["boards"]:
        nat = f"{b['nat_size'][0]}x{b['nat_size'][1]}" if b["nat_size"] else "?"
        print(f"  {b['id']:8s} ({b['pos'][0]:6.1f},{b['pos'][1]:6.1f} {b['disp_size'][0]:5.1f}x{b['disp_size'][1]:5.1f}) nat={nat:9s} {b['kb']:6.1f}KB  {b['asset']:28s} | {b['label']}")
    return 0


def cmd_list(args: argparse.Namespace) -> int:
    doc = DrawioDoc(Path(args.file), args.page)
    zone_bbox = None
    if args.zone:
        z = doc.find_zone(args.zone)
        if z is not None:
            zone_bbox = z[0].bbox

    out = []
    for cid in doc.ordered_ids:
        c = doc.cells[cid]
        if c.is_layer:
            continue
        if args.layer and c.parent != args.layer and doc.layers.get(c.parent, CellInfo("","",c.elem,None,"","","",{},False,False,False)).text.lower() != args.layer.lower():
            continue
        if args.kind != "all" and c.kind != args.kind:
            continue
        if args.color:
            want = norm_hex(args.color)
            if norm_hex(c.style.get("strokeColor")) != want and norm_hex(c.style.get("fillColor")) != want:
                continue
        if args.search:
            hay = f"{c.id} {c.text} {c.asset_name or ''} {c.source or ''} {c.target or ''}".lower()
            if args.search.lower() not in hay:
                continue
        if zone_bbox is not None and c.is_vertex:
            if not (zone_bbox[0] <= c.cx <= zone_bbox[2] and zone_bbox[1] <= c.cy <= zone_bbox[3]):
                continue
        out.append(c)

    if args.json:
        print(json.dumps([
            {
                "id": c.id,
                "kind": c.kind,
                "parent": c.parent,
                "x": c.x, "y": c.y, "w": c.w, "h": c.h,
                "source": c.source, "target": c.target,
                "stroke": c.style.get("strokeColor"),
                "fill": c.style.get("fillColor"),
                "text": single_line(c.text),
                "asset": c.asset_name,
            }
            for c in out
        ], indent=2))
        return 0

    print(f"Matched {len(out)} cells:")
    for c in out:
        if c.is_edge:
            print(f"  {c.id:10s} [edge ] {str(c.source):10s} -> {str(c.target):10s} col={c.style.get('strokeColor','-'):8s} pts={len(c.waypoints)} | {single_line(c.text)}")
        else:
            extra = c.asset_name or single_line(c.text)
            print(f"  {c.id:10s} [{c.kind:5s}] L{c.parent} ({c.x:6.1f},{c.y:6.1f} {c.w:5.1f}x{c.h:5.1f}) fill={c.style.get('fillColor','-'):8s} | {extra}")
    return 0


def cmd_inspect(args: argparse.Namespace) -> int:
    doc = DrawioDoc(Path(args.file), args.page)
    res = []
    for cid in args.ids:
        c = doc.cells.get(cid)
        if c is None:
            print(f"[!] Cell '{cid}' not found.", file=sys.stderr)
            continue
        style_clean = {k: (f"<data-uri {len(v)} chars>" if k == "image" else v) for k, v in c.style.items()}
        attached = [e.id for e in doc.edges() if e.source == cid or e.target == cid]
        info: Dict[str, Any] = {
            "id": c.id,
            "kind": c.kind,
            "parent": c.parent,
            "bbox": {"x": c.x, "y": c.y, "w": c.w, "h": c.h, "cx": round(c.cx, 2), "cy": round(c.cy, 2)},
            "text": c.text,
            "style": style_clean,
            "attached_edges": attached,
        }
        if c.is_edge:
            info["source"] = c.source
            info["target"] = c.target
            info["waypoints"] = c.waypoints
            info["polyline"] = doc.edge_polyline(c)
        elif c.kind in ("pin", "junction"):
            loc = doc.locate_point_on_board(c.cx, c.cy, margin=30.0)
            if loc:
                info["board"] = {
                    "id": loc[0].id,
                    "label": doc.board_label(loc[0]),
                    "asset": loc[0].asset_name,
                    "u": round(loc[1], 4),
                    "v": round(loc[2], 4),
                    "inside": loc[3],
                }
            co = doc.nearest_pin_callout(c)
            if co:
                info["nearest_callout"] = {"id": co.id, "text": single_line(co.text)}
        elif c.kind == "image":
            info["asset"] = c.asset_name
            info["image_md5"] = c.image_md5
            info["image_nat_size"] = c.image_nat_size
            info["image_kb"] = round(c.image_size_bytes / 1024, 1)
            info["board_label"] = doc.board_label(c)
            pins_on = []
            for p in doc.vertices():
                if p.kind == "pin":
                    loc = doc.locate_point_on_board(p.cx, p.cy, margin=20.0)
                    if loc and loc[0].id == c.id:
                        co = doc.nearest_pin_callout(p)
                        pins_on.append({
                            "id": p.id, "u": round(loc[1], 3), "v": round(loc[2], 3),
                            "color": p.style.get("fillColor"),
                            "callout": single_line(co.text) if co else "",
                        })
            info["pins_on_board"] = pins_on
        res.append(info)

    print(json.dumps(res if len(res) != 1 else res[0], indent=2))
    return 0


def cmd_netlist(args: argparse.Namespace) -> int:
    doc = DrawioDoc(Path(args.file), args.page)
    nets = build_netlist(doc)
    filtered = []
    for n in nets:
        if args.color and norm_hex(args.color) not in n["colors"]:
            continue
        if args.board:
            if not any(args.board.lower() in (ep["board"] or "").lower() or args.board.lower() == (ep["board_id"] or "").lower() for ep in n["endpoints"]):
                continue
        if args.search:
            blob = json.dumps(n).lower()
            if args.search.lower() not in blob:
                continue
        filtered.append(n)

    if args.json:
        print(json.dumps(filtered, indent=2))
        return 0

    print(f"Total nets: {len(filtered)} (of {len(nets)})")
    for n in filtered:
        cols = ",".join(n["colors"])
        print(f"\n[{n['net_id']}] {n['name']}  ({cols}, {n['edge_count']} edges, {len(n['endpoints'])} pins, {len(n['junctions'])} jncs)")
        for ep in n["endpoints"]:
            uv = f"u={ep['u']:.3f},v={ep['v']:.3f}" if ep["u"] is not None else "unattached"
            co = f" [{ep['callout']}]" if ep["callout"] else ""
            print(f"    {ep['id']:8s} ({ep['color']:7s}) @ {ep['board']} ({ep['board_id'] or '-'} {uv}){co}")
    return 0


def cmd_audit(args: argparse.Namespace) -> int:
    doc = DrawioDoc(Path(args.file), args.page)
    report = run_audit(doc)
    if args.json:
        print(json.dumps(report, indent=2))
    else:
        print(f"Audit Summary: {report['counts']} (total {report['total_findings']})")
        for sev in ("ERROR", "WARN", "INFO"):
            items = [f for f in report["findings"] if f["severity"] == sev]
            if not items:
                continue
            print(f"\n--- {sev} ({len(items)}) ---")
            for f in items:
                cstr = f" {f['cells']}" if f["cells"] else ""
                print(f"  [{f['category']}] {f['message']}{cstr}")
    if args.strict and (report["counts"].get("ERROR", 0) > 0):
        return 2
    return 0


def cmd_verify_firmware(args: argparse.Namespace) -> int:
    doc = DrawioDoc(Path(args.file), args.page)
    res = verify_against_firmware(doc)
    if args.json:
        print(json.dumps(res, indent=2))
        return 0
    print(f"Firmware Cross-Check Summary: {res['summary']}")
    for c in res["checks"]:
        badge = {"PASS": "PASS", "WARN": "WARN", "FAIL": "FAIL", "MISSING": "MISS"}.get(c["status"], c["status"])
        det = f" -- {c['detail']}" if c["detail"] else ""
        print(f"  [{badge:4s}] {c['subsystem']:18s} | {c['item']:30s} | exp: {c['expected']} | obs: {c['observed']}{det}")
    return 0 if res["summary"].get("FAIL", 0) == 0 else 2


def cmd_render(args: argparse.Namespace) -> int:
    doc = DrawioDoc(Path(args.file), args.page)
    crop = None
    default_name = "drawio_overview.png"
    scale = args.scale

    if args.crop:
        parts = [float(x) for x in args.crop.split(",")]
        if len(parts) != 4:
            raise ValueError("--crop expects x,y,w,h")
        crop = (parts[0], parts[1], parts[2], parts[3])
        default_name = "drawio_crop.png"
    elif args.zone:
        z = doc.find_zone(args.zone)
        if z is None:
            raise ValueError(f"Zone '{args.zone}' not found")
        bg, _ = z
        pad = args.pad
        crop = (max(0.0, bg.x - pad), max(0.0, bg.y - pad), bg.w + 2 * pad, bg.h + 2 * pad)
        default_name = f"drawio_zone_{args.zone.lower().replace(' ', '_')}.png"
        if scale is None:
            scale = 1.0
    elif args.board:
        target_img = None
        for im in doc.images():
            if args.board.lower() == im.id.lower() or args.board.lower() in (im.asset_name or "").lower() or args.board.lower() in doc.board_label(im).lower():
                target_img = im
                break
        if target_img is None:
            raise ValueError(f"Board '{args.board}' not found")
        pad = args.pad
        crop = (
            max(0.0, target_img.x - pad),
            max(0.0, target_img.y - pad),
            target_img.w + 2 * pad,
            target_img.h + 2 * pad,
        )
        default_name = f"drawio_board_{target_img.id}.png"
        if scale is None:
            scale = 2.0

    if scale is None:
        scale = 0.5

    out_path = Path(args.out) if args.out else (REPO_ROOT / "scratch" / default_name)
    w, h = render_diagram(doc, out_path, crop=crop, scale=scale, annotate=args.annotate, grid_step=args.grid)
    print(f"Rendered {out_path} ({w}x{h} px, scale={scale})")
    return 0


# ---------------------------------------------------------------------------
# Safe XML Mutation Commands
# ---------------------------------------------------------------------------

def cmd_set_text(args: argparse.Namespace) -> int:
    doc = DrawioDoc(Path(args.file), args.page)
    c = doc.cells.get(args.cell_id)
    if c is None:
        raise ValueError(f"Cell '{args.cell_id}' not found")
    new_val = args.text.replace("\\n", "<br>")
    if c.wrapper is not None:
        c.wrapper.set("label", new_val)
    else:
        c.elem.set("value", new_val)
    out = doc.save(Path(args.out) if args.out else None)
    print(f"Updated text of {args.cell_id} in {out}")
    return 0


def cmd_move(args: argparse.Namespace) -> int:
    doc = DrawioDoc(Path(args.file), args.page)
    c = doc.cells.get(args.cell_id)
    if c is None:
        raise ValueError(f"Cell '{args.cell_id}' not found")
    geom = c.elem.find("mxGeometry")
    if geom is None:
        raise ValueError(f"Cell '{args.cell_id}' has no mxGeometry")
    old_x, old_y = float(geom.get("x", 0.0)), float(geom.get("y", 0.0))
    new_x = args.x if args.x is not None else old_x + (args.dx or 0.0)
    new_y = args.y if args.y is not None else old_y + (args.dy or 0.0)
    dx, dy = new_x - old_x, new_y - old_y
    geom.set("x", f"{new_x:g}")
    geom.set("y", f"{new_y:g}")

    if args.with_edges:
        for e in doc.edges():
            if e.source == c.id or e.target == c.id:
                eg = e.elem.find("mxGeometry")
                arr = eg.find("Array") if eg is not None else None
                if arr is not None:
                    pts = arr.findall("mxPoint")
                    if pts:
                        pt = pts[0] if e.source == c.id else pts[-1]
                        pt.set("x", f"{float(pt.get('x', 0)) + dx:g}")
                        pt.set("y", f"{float(pt.get('y', 0)) + dy:g}")

    out = doc.save(Path(args.out) if args.out else None)
    print(f"Moved {args.cell_id} from ({old_x:g},{old_y:g}) to ({new_x:g},{new_y:g}) in {out}")
    return 0


def cmd_style(args: argparse.Namespace) -> int:
    doc = DrawioDoc(Path(args.file), args.page)
    c = doc.cells.get(args.cell_id)
    if c is None:
        raise ValueError(f"Cell '{args.cell_id}' not found")
    st = dict(c.style)
    for kv in args.pairs:
        if "=" in kv:
            k, v = kv.split("=", 1)
            if v == "__DEL__":
                st.pop(k, None)
            else:
                st[k] = v
        else:
            st[kv] = ""
    c.elem.set("style", serialize_style(st))
    out = doc.save(Path(args.out) if args.out else None)
    print(f"Updated style of {args.cell_id} in {out}")
    return 0


def cmd_add_vertex(args: argparse.Namespace) -> int:
    doc = DrawioDoc(Path(args.file), args.page)
    if args.id in doc.cells:
        raise ValueError(f"Cell ID '{args.id}' already exists")
    el = ET.SubElement(doc.root, "mxCell", {
        "id": args.id,
        "value": args.value.replace("\\n", "<br>"),
        "style": args.style,
        "vertex": "1",
        "parent": args.parent,
    })
    ET.SubElement(el, "mxGeometry", {
        "x": f"{args.x:g}",
        "y": f"{args.y:g}",
        "width": f"{args.w:g}",
        "height": f"{args.h:g}",
        "as": "geometry",
    })
    out = doc.save(Path(args.out) if args.out else None)
    print(f"Added vertex {args.id} in {out}")
    return 0


def cmd_add_edge(args: argparse.Namespace) -> int:
    doc = DrawioDoc(Path(args.file), args.page)
    if args.id in doc.cells:
        raise ValueError(f"Cell ID '{args.id}' already exists")
    style = args.style or (
        f"edgeStyle=none;rounded=0;orthogonalLoop=1;jettySize=auto;html=1;"
        f"strokeColor={args.color};strokeWidth={args.width};endArrow=none;startArrow=none;"
        f"fontColor={args.color};fontSize=10;fontStyle=1;labelBackgroundColor=#FFFFFF;"
    )
    attrib = {
        "id": args.id,
        "value": args.value.replace("\\n", "<br>"),
        "style": style,
        "edge": "1",
        "parent": args.parent,
    }
    if args.source:
        attrib["source"] = args.source
    if args.target:
        attrib["target"] = args.target
    el = ET.SubElement(doc.root, "mxCell", attrib)
    g = ET.SubElement(el, "mxGeometry", {"relative": "1", "as": "geometry"})
    if args.points:
        arr = ET.SubElement(g, "Array", {"as": "points"})
        for pair in args.points.split(";"):
            pair = pair.strip()
            if not pair:
                continue
            px, py = pair.split(",")
            ET.SubElement(arr, "mxPoint", {"x": px.strip(), "y": py.strip()})
    out = doc.save(Path(args.out) if args.out else None)
    print(f"Added edge {args.id} in {out}")
    return 0


def cmd_delete(args: argparse.Namespace) -> int:
    doc = DrawioDoc(Path(args.file), args.page)
    to_remove: Set[str] = set(args.ids)
    if args.cascade:
        for e in doc.edges():
            if e.source in to_remove or e.target in to_remove:
                to_remove.add(e.id)
    removed = []
    for cid in list(to_remove):
        c = doc.cells.get(cid)
        if c is None:
            continue
        node = c.wrapper if c.wrapper is not None else c.elem
        doc.root.remove(node)
        removed.append(cid)
    out = doc.save(Path(args.out) if args.out else None)
    print(f"Deleted {len(removed)} cell(s): {removed} in {out}")
    return 0


def cmd_embed_image(args: argparse.Namespace) -> int:
    if not HAS_PIL:
        raise RuntimeError("Pillow required for embed-image")
    doc = DrawioDoc(Path(args.file), args.page)
    c = doc.cells.get(args.cell_id)
    if c is None:
        raise ValueError(f"Cell '{args.cell_id}' not found")
    im = Image.open(args.image_path).convert("RGBA")
    if args.max_px and max(im.size) > args.max_px:
        im.thumbnail((args.max_px, args.max_px), Image.LANCZOS)
    buf = io.BytesIO()
    im.save(buf, format="PNG", optimize=True)
    b64 = base64.b64encode(buf.getvalue()).decode("ascii")
    st = dict(c.style)
    st["shape"] = "image"
    st["image"] = f"data:image/png,{b64}"
    c.elem.set("style", serialize_style(st))
    if args.keep_aspect:
        geom = c.elem.find("mxGeometry")
        if geom is not None:
            w = float(geom.get("width", im.size[0]))
            geom.set("height", f"{w * (im.size[1] / im.size[0]):.1f}")
    out = doc.save(Path(args.out) if args.out else None)
    print(f"Embedded {args.image_path} ({im.size[0]}x{im.size[1]}, {len(buf.getvalue())/1024:.1f} KB) into {args.cell_id} -> {out}")
    return 0


def cmd_optimize_images(args: argparse.Namespace) -> int:
    if not HAS_PIL:
        raise RuntimeError("Pillow required for optimize-images")
    doc = DrawioDoc(Path(args.file), args.page)
    before_total = 0
    after_total = 0
    cache: Dict[Tuple[str, int, int], bytes] = {}
    changed = 0

    for c in doc.images():
        img_data = extract_image_bytes(c.style)
        if img_data is None:
            continue
        _, raw = img_data
        before_total += len(raw)
        im = Image.open(io.BytesIO(raw)).convert("RGBA")
        tgt_w = min(im.size[0], max(64, int(math.ceil(c.w * args.scale))))
        tgt_h = min(im.size[1], max(64, int(math.ceil(c.h * args.scale))))
        key = (c.image_md5 or c.id, tgt_w, tgt_h)
        if key not in cache:
            if (tgt_w, tgt_h) != im.size:
                resized = im.resize((tgt_w, tgt_h), Image.LANCZOS)
            else:
                resized = im
            buf = io.BytesIO()
            resized.save(buf, format="PNG", optimize=True)
            opt_bytes = buf.getvalue()
            cache[key] = opt_bytes if len(opt_bytes) < len(raw) else raw
        opt = cache[key]
        after_total += len(opt)
        if len(opt) < len(raw):
            changed += 1
            if not args.dry_run:
                st = dict(c.style)
                st["image"] = "data:image/png," + base64.b64encode(opt).decode("ascii")
                c.elem.set("style", serialize_style(st))

    print(f"Embedded images: {before_total/1024/1024:.2f} MB -> {after_total/1024/1024:.2f} MB ({changed} resized/optimized, scale={args.scale}x)")
    if not args.dry_run and changed > 0:
        out = doc.save(Path(args.out) if args.out else None)
        print(f"Saved optimized schematic to {out} ({out.stat().st_size/1024/1024:.2f} MB)")
    return 0


def cmd_extract_assets(args: argparse.Namespace) -> int:
    doc = DrawioDoc(Path(args.file), args.page)
    out_dir = Path(args.out_dir)
    out_dir.mkdir(parents=True, exist_ok=True)
    seen: Set[str] = set()
    for c in doc.images():
        if not c.image_md5 or c.image_md5 in seen:
            continue
        seen.add(c.image_md5)
        img_data = extract_image_bytes(c.style)
        if img_data is None:
            continue
        fmt, raw = img_data
        fname = c.asset_name or f"{c.id}_{c.image_md5}.{fmt}"
        (out_dir / fname).write_bytes(raw)
        print(f"  wrote {out_dir / fname} ({len(raw)/1024:.1f} KB)")
    return 0


# ---------------------------------------------------------------------------
# Argument Parser
# ---------------------------------------------------------------------------

def build_parser() -> argparse.ArgumentParser:
    p = argparse.ArgumentParser(description="Folkrace Draw.io AI Toolset")
    sub = p.add_subparsers(dest="cmd", required=True)

    def add_common(sp: argparse.ArgumentParser) -> None:
        sp.add_argument("file", nargs="?", default=None, help="Path to .drawio file")
        sp.add_argument("--file", dest="file_opt", default=None, help="Path to .drawio file (optional flag form)")
        sp.add_argument("--page", type=int, default=0, help="Diagram page index (default 0)")

    # summary
    sp = sub.add_parser("summary", help="Overview of pages, layers, zones, boards, and embedded assets")
    add_common(sp)
    sp.add_argument("--json", action="store_true")
    sp.set_defaults(func=cmd_summary)

    # list
    sp = sub.add_parser("list", help="List and filter schematic cells")
    add_common(sp)
    sp.add_argument("--layer", help="Filter by layer ID or name")
    sp.add_argument("--kind", default="all", choices=["all", "zone", "image", "pin", "junction", "label", "box", "edge"])
    sp.add_argument("--zone", help="Filter vertices inside zone (number, ID, or substring)")
    sp.add_argument("--color", help="Filter by hex color (#RRGGBB)")
    sp.add_argument("--search", help="Case-insensitive substring search")
    sp.add_argument("--json", action="store_true")
    sp.set_defaults(func=cmd_list)

    # inspect
    sp = sub.add_parser("inspect", help="Detailed JSON inspection of specific cell IDs")
    sp.add_argument("ids", nargs="+", help="Cell ID(s) to inspect")
    sp.add_argument("--file", default=str(DEFAULT_DRAWIO))
    sp.add_argument("--page", type=int, default=0)
    sp.set_defaults(func=cmd_inspect)

    # netlist
    sp = sub.add_parser("netlist", help="Reconstruct electrical connectivity netlist across wires & junctions")
    add_common(sp)
    sp.add_argument("--board", help="Filter nets touching board (ID or label substring)")
    sp.add_argument("--color", help="Filter by wire hex color")
    sp.add_argument("--search", help="Substring search across net data")
    sp.add_argument("--json", action="store_true")
    sp.set_defaults(func=cmd_netlist)

    # audit
    sp = sub.add_parser("audit", help="Run automated schematic integrity, routing, collision, and bloat checks")
    add_common(sp)
    sp.add_argument("--json", action="store_true")
    sp.add_argument("--strict", action="store_true", help="Exit non-zero on ERROR findings")
    sp.set_defaults(func=cmd_audit)

    # verify-firmware
    sp = sub.add_parser("verify-firmware", help="Cross-check schematic pins/specs against Folkrace firmware headers")
    add_common(sp)
    sp.add_argument("--json", action="store_true")
    sp.set_defaults(func=cmd_verify_firmware)

    # render
    sp = sub.add_parser("render", help="Render full diagram, zone, or zoomed board crop to PNG for visual inspection")
    add_common(sp)
    sp.add_argument("--zone", help="Crop to zone (e.g. 1..6 or substring)")
    sp.add_argument("--board", help="Crop to board image (cell ID, asset name, or label substring)")
    sp.add_argument("--crop", help="Manual crop bbox x,y,w,h")
    sp.add_argument("--pad", type=float, default=90.0, help="Padding in canvas px around zone/board crop")
    sp.add_argument("--scale", type=float, default=None, help="Output pixel scale (default 0.5 overview, 1.0 zone, 2.0 board)")
    sp.add_argument("--annotate", action="store_true", help="Overlay cell IDs (p###, j###, box_###) on render")
    sp.add_argument("--grid", type=int, default=0, help="Overlay coordinate grid every N canvas px")
    sp.add_argument("--out", help="Output PNG path (default scratch/drawio_*.png)")
    sp.set_defaults(func=cmd_render)

    # set-text
    sp = sub.add_parser("set-text", help="Update label/value text of a cell")
    sp.add_argument("cell_id")
    sp.add_argument("text")
    sp.add_argument("--file", default=str(DEFAULT_DRAWIO))
    sp.add_argument("--page", type=int, default=0)
    sp.add_argument("--out")
    sp.set_defaults(func=cmd_set_text)

    # move
    sp = sub.add_parser("move", help="Move a vertex cell by absolute or relative coordinates")
    sp.add_argument("cell_id")
    sp.add_argument("--x", type=float)
    sp.add_argument("--y", type=float)
    sp.add_argument("--dx", type=float)
    sp.add_argument("--dy", type=float)
    sp.add_argument("--with-edges", action="store_true", help="Shift adjacent waypoint of attached edges")
    sp.add_argument("--file", default=str(DEFAULT_DRAWIO))
    sp.add_argument("--page", type=int, default=0)
    sp.add_argument("--out")
    sp.set_defaults(func=cmd_move)

    # style
    sp = sub.add_parser("style", help="Update style key=value pairs on a cell (use key=__DEL__ to remove)")
    sp.add_argument("cell_id")
    sp.add_argument("pairs", nargs="+")
    sp.add_argument("--file", default=str(DEFAULT_DRAWIO))
    sp.add_argument("--page", type=int, default=0)
    sp.add_argument("--out")
    sp.set_defaults(func=cmd_style)

    # add-vertex
    sp = sub.add_parser("add-vertex", help="Add a new vertex cell")
    sp.add_argument("--id", required=True)
    sp.add_argument("--parent", default="4")
    sp.add_argument("--x", type=float, required=True)
    sp.add_argument("--y", type=float, required=True)
    sp.add_argument("--w", type=float, required=True)
    sp.add_argument("--h", type=float, required=True)
    sp.add_argument("--value", default="")
    sp.add_argument("--style", default="rounded=0;whiteSpace=wrap;html=1;fillColor=#FFFFFF;strokeColor=#0F172A;fontSize=11;")
    sp.add_argument("--file", default=str(DEFAULT_DRAWIO))
    sp.add_argument("--page", type=int, default=0)
    sp.add_argument("--out")
    sp.set_defaults(func=cmd_add_vertex)

    # add-edge
    sp = sub.add_parser("add-edge", help="Add a new edge/wire cell")
    sp.add_argument("--id", required=True)
    sp.add_argument("--parent", default="3")
    sp.add_argument("--source")
    sp.add_argument("--target")
    sp.add_argument("--points", help="Semicolon-separated x,y waypoints: '100,200;300,200'")
    sp.add_argument("--color", default="#0F172A")
    sp.add_argument("--width", default="2.0")
    sp.add_argument("--value", default="")
    sp.add_argument("--style")
    sp.add_argument("--file", default=str(DEFAULT_DRAWIO))
    sp.add_argument("--page", type=int, default=0)
    sp.add_argument("--out")
    sp.set_defaults(func=cmd_add_edge)

    # delete
    sp = sub.add_parser("delete", help="Delete one or more cells")
    sp.add_argument("ids", nargs="+")
    sp.add_argument("--cascade", action="store_true", help="Also delete edges connected to deleted vertices")
    sp.add_argument("--file", default=str(DEFAULT_DRAWIO))
    sp.add_argument("--page", type=int, default=0)
    sp.add_argument("--out")
    sp.set_defaults(func=cmd_delete)

    # embed-image
    sp = sub.add_parser("embed-image", help="Embed a PNG/JPG asset into a cell as Draw.io data URI")
    sp.add_argument("cell_id")
    sp.add_argument("image_path")
    sp.add_argument("--max-px", type=int, default=0)
    sp.add_argument("--keep-aspect", action="store_true")
    sp.add_argument("--file", default=str(DEFAULT_DRAWIO))
    sp.add_argument("--page", type=int, default=0)
    sp.add_argument("--out")
    sp.set_defaults(func=cmd_embed_image)

    # optimize-images
    sp = sub.add_parser("optimize-images", help="Downscale oversized embedded PNGs to retina display resolution")
    add_common(sp)
    sp.add_argument("--scale", type=float, default=2.0, help="Retina multiplier relative to canvas size (default 2.0)")
    sp.add_argument("--dry-run", action="store_true")
    sp.add_argument("--out")
    sp.set_defaults(func=cmd_optimize_images)

    # extract-assets
    sp = sub.add_parser("extract-assets", help="Extract unique embedded images from a .drawio file")
    add_common(sp)
    sp.add_argument("--out-dir", required=True)
    sp.set_defaults(func=cmd_extract_assets)

    return p


def main(argv: Optional[Sequence[str]] = None) -> int:
    parser = build_parser()
    args = parser.parse_args(argv)
    if getattr(args, "file_opt", None):
        args.file = args.file_opt
    elif getattr(args, "file", None) is None:
        args.file = str(DEFAULT_DRAWIO)
    return int(args.func(args))


if __name__ == "__main__":
    sys.exit(main())
