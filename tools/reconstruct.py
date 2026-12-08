#!/usr/bin/env python3
"""Reconstruct a diagnostic scan using measured camera intrinsics and ARCore poses.
Requires COLMAP on PATH (CUDA build for dense reconstruction); Python stdlib only.
"""
import argparse
import collections
import csv
import json
import math
from pathlib import Path
import re
import shutil
import sqlite3
import struct
import subprocess
import zipfile


def rotation(q):
    w, x, y, z = q
    return ((1-2*(y*y+z*z), 2*(x*y-z*w), 2*(x*z+y*w)),
            (2*(x*y+z*w), 1-2*(x*x+z*z), 2*(y*z-x*w)),
            (2*(x*z-y*w), 2*(y*z+x*w), 1-2*(x*x+y*y)))


def colmap_pose(t, xyzw):
    """ARCore camera->anchor OpenGL to COLMAP anchor->camera OpenCV."""
    n = math.sqrt(sum(x*x for x in xyzw))
    if not math.isfinite(n) or n < 1e-8:
        raise ValueError("Invalid quaternion")
    x, y, z, w = (v/n for v in xyzw)
    # q_cv = q_x180 * inverse(q_ar)
    q = (x, w, z, -y)
    r = rotation(q)
    return q, tuple(-sum(a*b for a, b in zip(row, t)) for row in r)


def load_session(source, images):
    with zipfile.ZipFile(source) as archive:
        meta = json.loads(archive.read("metadata.json"))
        if meta["schema"] != 1:
            raise ValueError("Unsupported scan schema")
        rows = list(csv.DictReader(archive.read("rgb.csv").decode().splitlines()))
        if len(rows) < 3 or len(rows) > 180:
            raise ValueError("Need 3–180 RGB frames; scan with the diagnostic mode")
        seen = set()
        for row in rows:
            name = row["image"]
            if not re.fullmatch(r"rgb/[0-9]+\.jpg", name) or name in seen:
                raise ValueError("Invalid or duplicate image path: " + name)
            seen.add(name)
            width, height = (int(row[k]) for k in ("width", "height"))
            vals = tuple(float(row[k]) for k in
                         ("fx", "fy", "cx", "cy", "x_m", "y_m", "z_m", "qx", "qy", "qz", "qw"))
            if not all(map(math.isfinite, vals)) or min(width, height, vals[0], vals[1]) <= 0:
                raise ValueError("Invalid calibration or pose")
            p = images / name
            p.parent.mkdir(parents=True, exist_ok=True)
            with archive.open(name) as src, p.open("wb") as dst:
                shutil.copyfileobj(src, dst)
    return rows


def numbers(values):
    return " ".join(format(v, ".12g") for v in values)


def create_model(db, rows, model):
    by_name = {r["image"]: r for r in rows}
    with sqlite3.connect(db) as con:
        records = con.execute("SELECT image_id,name,camera_id FROM images ORDER BY image_id").fetchall()
        cameras = con.execute("SELECT camera_id,model,width,height,params FROM cameras").fetchall()
    if {r[1] for r in records} != set(by_name):
        raise RuntimeError("COLMAP did not extract all requested images")
    by_cam = {c[0]: c for c in cameras}
    camera_lines, image_lines, refs = {}, [], []
    for image_id, name, cam_id in records:
        row = by_name[name]
        w, h = (int(row[k]) for k in ("width", "height"))
        params = tuple(float(row[k]) for k in ("fx", "fy", "cx", "cy"))
        _, kind, dw, dh, blob = by_cam[cam_id]
        if kind != 1 or (dw, dh) != (w, h) or len(blob) != 32:
            raise RuntimeError("Unexpected COLMAP camera model or dimensions")
        stored = struct.unpack("<4d", blob)
        if any(abs(a-b) > 1e-5 for a, b in zip(stored, params)):
            raise RuntimeError("COLMAP intrinsics do not match captured intrinsics")
        line = f"{cam_id} PINHOLE {w} {h} {numbers(params)}"
        if cam_id in camera_lines and camera_lines[cam_id] != line:
            raise RuntimeError("COLMAP reused incompatible camera")
        camera_lines[cam_id] = line
        t = tuple(float(row[k]) for k in ("x_m", "y_m", "z_m"))
        q = tuple(float(row[k]) for k in ("qx", "qy", "qz", "qw"))
        rot, trans = colmap_pose(t, q)
        image_lines.append(f"{image_id} {numbers(rot)} {numbers(trans)} {cam_id} {name}\n")
        refs.append(f"{name} {numbers(t)}")
    (model / "cameras.txt").write_text("\n".join(camera_lines.values()) + "\n")
    (model / "images.txt").write_text("\n".join(image_lines) + "\n")
    (model / "points3D.txt").write_text("")
    (model.parent / "centers.txt").write_text("\n".join(refs) + "\n")


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("session", type=Path)
    parser.add_argument("output", type=Path, help="New or empty working directory")
    parser.add_argument("--colmap", default="colmap")
    parser.add_argument("--fixed-poses", action="store_true", help="Do not run bundle adjustment")
    parser.add_argument("--sparse-only", action="store_true", help="Skip CUDA dense stereo")
    parser.add_argument("--cpu-features", action="store_true", help="CPU feature extraction and matching")
    args = parser.parse_args()
    out = args.output.resolve()
    out.mkdir(parents=True, exist_ok=True)
    if any(out.iterdir()):
        parser.error("Output directory must be empty")
    images, seed, sparse, adjusted, aligned, dense = (
        out / name for name in ("images", "seed", "sparse", "adjusted", "aligned", "dense"))
    for d in (images, seed, sparse, adjusted, aligned, dense):
        d.mkdir()
    rows = load_session(args.session, images)
    db = out / "database.db"

    def run(command, *options):
        cmd = [args.colmap, command, *map(str, options)]
        print("+", subprocess.list2cmdline(cmd), flush=True)
        subprocess.run(cmd, check=True)

    def option(command, *names):
        result = subprocess.run([args.colmap, command, "-h"],
                                stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True)
        for name in names:
            if name in result.stdout:
                return name
        raise RuntimeError(f"No supported option for {command}: {names}")

    # Group exact intrinsics; do not silently assume all images use one camera calibration.
    groups = collections.defaultdict(list)
    for row in rows:
        groups[tuple(row[k] for k in ("width", "height", "fx", "fy", "cx", "cy"))].append(row["image"])
    extract_gpu = option("feature_extractor", "--FeatureExtraction.use_gpu", "--SiftExtraction.use_gpu")
    match_gpu = option("exhaustive_matcher", "--FeatureMatching.use_gpu", "--SiftMatching.use_gpu")
    for i, (calibration, names) in enumerate(groups.items()):
        image_list = out / f"images-{i}.txt"
        image_list.write_text("\n".join(names) + "\n")
        run("feature_extractor", "--database_path", db, "--image_path", images,
            "--image_list_path", image_list, "--ImageReader.single_camera_per_image", 1,
            "--ImageReader.camera_model", "PINHOLE", "--ImageReader.camera_params",
            ",".join(calibration[2:]), extract_gpu, int(not args.cpu_features))
    create_model(db, rows, seed)
    run("exhaustive_matcher", "--database_path", db, match_gpu, int(not args.cpu_features))
    run("point_triangulator", "--database_path", db, "--image_path", images,
        "--input_path", seed, "--output_path", sparse)
    model = sparse
    if not args.fixed_poses:
        run("bundle_adjuster", "--input_path", sparse, "--output_path", adjusted,
            "--BundleAdjustment.refine_focal_length", 0,
            "--BundleAdjustment.refine_principal_point", 0,
            "--BundleAdjustment.refine_extra_params", 0)
        error_option = option("model_aligner", "--alignment_max_error", "--robust_alignment_max_error")
        run("model_aligner", "--input_path", adjusted, "--output_path", aligned,
            "--ref_images_path", out / "centers.txt", "--ref_is_gps", 0,
            "--alignment_type", "custom", error_option, 0.03)
        model = aligned
    run("model_converter", "--input_path", model, "--output_path", out / "sparse.ply",
        "--output_type", "PLY")
    if not args.sparse_only:
        run("image_undistorter", "--image_path", images, "--input_path", model,
            "--output_path", dense, "--output_type", "COLMAP")
        run("patch_match_stereo", "--workspace_path", dense, "--PatchMatchStereo.geom_consistency", 1)
        run("stereo_fusion", "--workspace_path", dense, "--input_type", "geometric",
            "--output_path", out / "fused.ply")
    print("Reconstruction complete:", out)
    print("Scale comes from ARCore camera centres; ToF has not yet been fused.")


if __name__ == "__main__":
    main()
