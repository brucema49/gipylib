"""Export a refined display CSV from an existing RTD-TC road replay."""
import argparse
import csv
from dataclasses import replace
import hashlib
import json
from pathlib import Path
from types import SimpleNamespace
import xml.etree.ElementTree as ET

import numpy as np
import yaml

from src.core.road.display_refinement import refine_display
from src.core.road.road_config import RoadConfig
from src.core.road.road_map_service import RoadMapService
from src.core.road.road_display import RoadDisplayMatcher
from src.core.road.road_types import RoadEpochContext
from src.core.ins.earth_param import llh2ecef, cal_Ce2n
from src.core.ins.attitude import euler2dcm


def rematch_records(run, rows, service, config, times):
    """Causal display replay using archived navigation and rotation estimates.

    RSLT supplies position covariance; rotation diagnostics are sampled at
    motion updates. The reconstructed state is for visualization only.
    """
    nav = np.loadtxt(run / "navigation.rslt", comments="%",
                     usecols=(0, 1, 2, 3, 4, 6, 8, 9, 10, 11, 12, 13,
                              16, 17, 18, 25, 26, 27))
    nav = nav[nav[:, 5] > 0]
    epochs = 315964800 + nav[:, 0]*604800 + nav[:, 1]
    right = np.clip(np.searchsorted(epochs, times), 1, len(epochs)-1)
    index = np.where(abs(epochs[right-1]-times) <= abs(epochs[right]-times), right-1, right)
    if np.max(abs(epochs[index]-times)) > .001:
        raise ValueError("display epochs do not align with navigation.rslt")
    settings = yaml.safe_load((run / "config.yaml").read_text(encoding="utf-8"))
    ext = settings.get("vehicle_extrinsics", {})
    ins = settings["ins"]
    rotations = []
    if ext.get("enabled") and ext.get("estimate_rotation"):
        with (run / "vehicle_extrinsics.jsonl").open(encoding="utf-8") as stream:
            for line in stream:
                record = json.loads(line)
                if record["parameter"] == "rotation":
                    rotations.append((record["timestamp"], np.array(record["estimate"])))
    rotations.sort(key=lambda record: record[0])
    rotation_indices = np.searchsorted([record[0] for record in rotations], times, side="right")-1
    initial_angles = np.radians(ins.get("initial_imu_angle", [0, 0]))
    lever = np.asarray(ins.get("initial_imu_leverarm", [0, 0, 0]), dtype=float)
    if ext.get("enabled"):
        if ext.get("estimate_leverarm"):
            raise ValueError("display replay of estimated translation requires its complete diagnostic history")
        lever = np.asarray(ext.get("initial_leverarm_b_m", [0, 0, 0]), dtype=float)
    if np.linalg.norm(lever) > 1e-6:
        raise ValueError("RSLT display replay currently requires a zero vehicle lever arm")
    if ext.get("enabled"):
        rpy = np.radians(ext.get("initial_rotation_rpy_deg", [0, 0, 0]))
        initial_rotation = euler2dcm(rpy)
    else:
        initial_rotation = None
    matcher = RoadDisplayMatcher(replace(config, matched_track_path="", diagnostics_enable=False,
                                         diagnostics_path=""), service)
    result = []
    try:
        for old, n, time, ri in zip(rows, nav[index], times, rotation_indices, strict=True):
            lat, lon, height = n[2:5]
            la, lo = np.radians([lat, lon])
            ned = cal_Ce2n(la, lo)
            enu = np.stack((ned[1], ned[0], -ned[2]))
            north, east, up, ne, eu, un = n[6:12]
            def cross(value):
                return np.sign(value)*value**2
            position_covariance = np.array([
                [east**2, cross(ne), cross(eu)],
                [cross(ne), north**2, cross(un)],
                [cross(eu), cross(un), up**2],
            ])
            covariance = np.zeros((6, 6))
            covariance[:3, :3] = enu.T @ position_covariance @ enu
            rotation = rotations[ri][1] if ri >= 0 else initial_rotation
            ctx = RoadEpochContext(0, time, llh2ecef(la, lo, height), n[12:15],
                                   ned.T @ euler2dcm(np.radians(n[15:18])),
                                   initial_angles, lever, covariance, np.zeros(3),
                                   False, 0, None, rotation)
            match, graph = matcher.provider(ctx)
            displayed = matcher._build_result(
                SimpleNamespace(timestamp=time),
                (float(old["raw_lon"]), float(old["raw_lat"])),
                match, graph, gnss_updated=old["gnss_updated"] == "True")
            row = dict(old)
            row.update(status=displayed.status, snapshot_id=displayed.snapshot_id,
                       edge_id=displayed.edge_id or "", lane_id=displayed.lane_id or "",
                       display_lon=displayed.display_lonlat[0], display_lat=displayed.display_lonlat[1],
                       display_level=displayed.display_level, confidence=displayed.confidence,
                       source=displayed.source, degradation_reason=displayed.degradation_reason)
            result.append(row)
    finally:
        matcher.close()
    return result


def update_kml(template, destination, matched_csv, refined):
    """Replace only the display layer of a windowed comparison KML."""
    namespace = "http://www.opengis.net/kml/2.2"
    ET.register_namespace("", namespace)
    def tag(name):
        return f"{{{namespace}}}{name}"

    tree = ET.parse(template)
    document = tree.getroot().find(tag("Document"))
    description = document.find(tag("description"))
    meta = json.loads(description.text)
    layers = document.findall(tag("Folder"))
    if len(layers) != 3 or layers[2].findtext(tag("name")) != "Final road match":
        raise ValueError("expected a three-layer road comparison KML")
    blue = layers[2]
    origin = 315964800 + int(meta["gps_week"])*604800 + float(meta["start_sow"])
    end = origin + float(meta["duration"])
    segments = []
    current = []
    last = None
    counts = {}
    for row in refined:
        timestamp = float(row["timestamp"])
        if not origin <= timestamp < end:
            continue
        level = row["display_level"]
        counts[level] = counts.get(level, 0) + 1
        good = row["status"] == "matched" and level in {"road", "lane", "turn"}
        if current and (not good or timestamp-last > .75):
            segments.append(current)
            current = []
        if good:
            current.append(f"{float(row['display_lon']):.9f},{float(row['display_lat']):.9f},0")
        last = timestamp
    if current:
        segments.append(current)
    if not segments or sum(counts.values()) != round(float(meta["duration"])*2):
        raise ValueError("refined display must cover the KML window at 2 Hz")
    for placemark in blue.findall(tag("Placemark")):
        blue.remove(placemark)
    for index, coordinates in enumerate(segments, 1):
        placemark = ET.SubElement(blue, tag("Placemark"))
        ET.SubElement(placemark, tag("name")).text = f"Final road match {index}"
        ET.SubElement(placemark, tag("styleUrl")).text = "#display"
        geometry = ET.SubElement(placemark, tag("LineString" if len(coordinates) > 1 else "Point"))
        if len(coordinates) > 1:
            ET.SubElement(geometry, tag("tessellate")).text = "1"
        ET.SubElement(geometry, tag("altitudeMode")).text = "clampToGround"
        ET.SubElement(geometry, tag("coordinates")).text = " ".join(coordinates)
    meta.pop("matched_window_sha256", None)
    meta.update(display=sum(map(len, segments)), display_segments=len(segments),
                display_level_counts=counts, source_matched_csv=matched_csv.as_posix(),
                matched_csv_sha256=hashlib.sha256(matched_csv.read_bytes()).hexdigest())
    description.text = json.dumps(meta, ensure_ascii=False)
    temporary = destination.with_suffix(".pending.kml")
    ET.indent(tree, space="  ")
    tree.write(temporary, encoding="utf-8", xml_declaration=True)
    temporary.replace(destination)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("run", type=Path, help="Directory containing config.yaml and replay outputs")
    parser.add_argument("output", type=Path)
    parser.add_argument("--kml-template", type=Path)
    parser.add_argument("--kml-output", type=Path)
    parser.add_argument("--rematch", action="store_true",
                        help="Reassociate archived navigation using the current causal road matcher")
    args = parser.parse_args()
    if (args.kml_template is None) != (args.kml_output is None):
        parser.error("--kml-template and --kml-output must be supplied together")
    source = args.run / "matched.csv"
    if source.resolve() == args.output.resolve():
        parser.error("output must differ from matched.csv")
    config = RoadConfig.from_config(yaml.safe_load((args.run / "config.yaml").read_text(encoding="utf-8")))
    with source.open(encoding="utf-8", newline="") as stream:
        reader = csv.DictReader(stream)
        rows = list(reader)
        columns = reader.fieldnames
    times = np.array([float(row["timestamp"]) for row in rows])
    if not len(times) or np.any(np.diff(times) <= 0):
        parser.error("matched.csv must have strictly increasing epochs")
    # RSLT stores latitude, longitude, north/east standard deviations and
    # signed square root of their covariance.
    nav = np.loadtxt(args.run / "navigation.rslt", comments="%", usecols=(0, 1, 2, 3, 6, 8, 9, 11))
    nav = nav[nav[:, 4] > 0]
    epochs = 315964800 + nav[:, 0] * 604800 + nav[:, 1]
    right = np.clip(np.searchsorted(epochs, times), 1, len(epochs) - 1)
    index = np.where(abs(epochs[right-1]-times) <= abs(epochs[right]-times), right-1, right)
    raw = np.array([[float(row["raw_lat"]), float(row["raw_lon"])] for row in rows])
    if np.max(abs(times - epochs[index])) > .001 or np.max(abs(raw - nav[index, 2:4])) > 1e-8:
        parser.error("matched.csv raw points do not align with navigation.rslt")
    north, east, cross_root = nav[index, 5:8].T
    sigma = np.sqrt(.5 * (north**2 + east**2 + np.hypot(north**2-east**2, 2*cross_root**2)))
    cross = np.sign(cross_root)*cross_root**2
    covariance = np.empty((len(rows), 2, 2))
    covariance[:, 0, 0] = east**2
    covariance[:, 1, 1] = north**2
    covariance[:, 0, 1] = covariance[:, 1, 0] = cross
    service = RoadMapService(config)
    try:
        service.open()
        snapshot = service.snapshot()
        if snapshot is None or snapshot.graph.snapshot_id not in {r["snapshot_id"] for r in rows}:
            parser.error("offline map snapshot does not match the archived display run")
        if args.rematch:
            rows = rematch_records(args.run, rows, service, config, times)
        refined = refine_display(rows, snapshot, sigma, horizontal_covariance=covariance,
                                 lane_width=config.default_lane_width_m,
                                 estimate_missing=config.estimate_missing_width)
    finally:
        service.close()
    args.output.parent.mkdir(parents=True, exist_ok=True)
    temporary = args.output.with_suffix(args.output.suffix + ".tmp")
    with temporary.open("w", encoding="utf-8", newline="") as stream:
        writer = csv.DictWriter(stream, columns)
        writer.writeheader()
        writer.writerows(refined)
    temporary.replace(args.output)
    if args.kml_output is not None:
        update_kml(args.kml_template, args.kml_output, args.output, refined)


if __name__ == "__main__":
    main()
