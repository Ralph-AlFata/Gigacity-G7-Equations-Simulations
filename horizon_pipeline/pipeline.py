"""Run the local raw/scene → reference → baseline horizon workflow in a fresh directory."""

import argparse
import json
import sys
from datetime import datetime, timezone
from pathlib import Path

import numpy as np
import pandas as pd

from horizon_pipeline.horizon.config import DEFAULT_CONFIG, load_config
from horizon_pipeline.horizon.run import run_one, summary, write_results
from horizon_pipeline.raw.fetch import read_clip_list
from horizon_pipeline.raw.store import sha256
from horizon_pipeline.reference.alpamayo import build_alpamayo
from horizon_pipeline.reference.format import write_reference
from horizon_pipeline.reference.recorded import build_recorded
from horizon_pipeline.scene.build import build_scene, code_version, write_scene


def parse_args(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--clips", nargs="+", default=[])
    parser.add_argument("--clips-file", type=Path)
    parser.add_argument("--raw", type=Path, default=Path("data/raw"))
    parser.add_argument("--scenes", type=Path, help="explicitly reuse built scenes instead of rebuilding raw inputs")
    parser.add_argument("--ego-source", choices=["offline", "online"], default="offline")
    parser.add_argument("--alpamayo-from", type=Path, help="import model snapshots instead of creating recorded references")
    parser.add_argument("--config", type=Path, default=DEFAULT_CONFIG)
    parser.add_argument("--out", type=Path, required=True, help="new directory; existing runs are never overwritten")
    args = parser.parse_args(argv)
    if args.clips_file:
        args.clips += read_clip_list(args.clips_file)
    args.clips = list(dict.fromkeys(args.clips))
    if not args.clips:
        parser.error("give --clips and/or --clips-file")
    if any(Path(c).name != c or c in {".", ".."} for c in args.clips):
        parser.error("clip IDs must be single directory names")
    return args


def save_manifest(path, manifest):
    temporary = path.with_suffix(".tmp")
    temporary.write_text(json.dumps(manifest, indent=2, allow_nan=False) + "\n")
    temporary.replace(path)


def run(args):
    cfg = load_config(args.config)
    args.out.mkdir(parents=True, exist_ok=False)
    manifest_path = args.out / "manifest.json"
    manifest = {
        "complete": False, "status": "running", "code": code_version(),
        "started_utc": datetime.now(timezone.utc).isoformat(),
        "reference": "alpamayo" if args.alpamayo_from else "recorded",
        "method": cfg.method, "ego_source": args.ego_source, "clips": args.clips,
        "scene_mode": "reuse" if args.scenes else "rebuild_with_lidar",
        "source_hashes": {str(p.relative_to(Path(__file__).parent)): sha256(p)
                          for p in sorted(Path(__file__).parent.rglob("*.py"))},
        "config": cfg.to_dict(), "config_sha256": sha256(args.config),
        "limitations": ["Baseline research horizons; revised occupancy and contact validation are separate.",
                        "Recorded references use hindsight; imported snapshots do not execute model inference.",
                        "Offline reconstructed scene states are not fully causal perception."],
        "runs": [],
    }
    save_manifest(manifest_path, manifest)
    try:
        summaries = []
        for clip in args.clips:
            stage = {"clip_id": clip, "status": "running", "stage": "scene"}
            manifest["runs"].append(stage)
            save_manifest(manifest_path, manifest)
            print(f"{clip}: scene ({manifest['scene_mode']})", flush=True)
            if args.scenes:
                scene_dir = args.scenes / clip / args.ego_source
            else:
                scene_dir = write_scene(build_scene(args.raw / clip, args.ego_source, lidar=True),
                                        args.out / "scene")
            scene_meta = json.loads((scene_dir / "meta.json").read_text())
            if (scene_meta["clip_id"], scene_meta["ego_source"]) != (clip, args.ego_source):
                raise ValueError("scene identity does not match requested clip/source")
            objects = pd.read_parquet(scene_dir / "objects.parquet")
            if len(objects) and objects["in_scene"].isna().any():
                raise ValueError("scene has missing lidar visibility; rebuild with lidar enabled")
            stage.update(stage="reference", scene=str(scene_dir.resolve()))
            save_manifest(manifest_path, manifest)
            ref, ref_meta = (build_alpamayo(scene_dir, args.alpamayo_from / clip) if args.alpamayo_from
                             else build_recorded(scene_dir))
            ref_dir = write_reference(ref, ref_meta, args.out / "reference" / clip / args.ego_source / manifest["reference"])
            stage.update(stage="horizon", reference=str(ref_dir.resolve()))
            save_manifest(manifest_path, manifest)
            frame, meta = run_one(scene_dir, ref_dir, cfg, args.config)
            expected = set(map(tuple, ref[["tick", "sample"]].drop_duplicates().to_numpy()))
            actual = set(map(tuple, frame[["tick", "sample"]].to_numpy()))
            if len(frame) != len(expected) or actual != expected:
                raise ValueError("horizon output does not contain exactly one result per reference sample")
            if not (np.isfinite(frame.H_s).all() and (frame.H_s >= 0).all()
                    and (frame.H_s <= frame.T_cap_s + 1e-9).all()):
                raise ValueError("invalid horizon values")
            result_dir = write_results(frame, meta, cfg, args.out / "horizon" / clip / args.ego_source / manifest["reference"])
            stats = {"clip_id": clip, "n_plans": len(frame), "median_H_s": float(frame.H_s.median()),
                     "zero_fraction": float((frame.H_s == 0).mean()),
                     "capped_fraction": float(frame.capped.mean()),
                     "plans_with_missing_velocity": int((frame.n_no_velocity > 0).sum())}
            summaries.append(stats)
            stage.update(stage="done", status="complete", results=str(result_dir.resolve()), summary=stats,
                         artifacts={str(p.relative_to(args.out)): sha256(p)
                                    for folder in (ref_dir, result_dir) for p in sorted(folder.iterdir()) if p.is_file()})
            save_manifest(manifest_path, manifest)
            print(f"{clip}: {summary(frame)}", flush=True)
        pd.DataFrame(summaries).to_csv(args.out / "summary.csv", index=False)
        manifest.update(complete=True, status="complete", summary_sha256=sha256(args.out / "summary.csv"))
    except Exception as exc:
        manifest.update(status="failed", error=f"{type(exc).__name__}: {exc}")
        if manifest["runs"]:
            manifest["runs"][-1]["status"] = "failed"
        raise
    finally:
        manifest["finished_utc"] = datetime.now(timezone.utc).isoformat()
        save_manifest(manifest_path, manifest)
    return manifest


def main(argv=None):
    args = parse_args(argv)
    try:
        run(args)
    except (OSError, ValueError, KeyError) as exc:
        print(f"pipeline failed: {exc}", file=sys.stderr)
        return 1
    print(f"Complete: {args.out / 'manifest.json'}")
    return 0


if __name__ == "__main__":
    sys.exit(main())
