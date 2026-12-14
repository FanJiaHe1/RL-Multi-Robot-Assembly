"""Atomic single-file checkpoint bundles, explicit schema validation and RNG."""
import hashlib
import json
import os
from pathlib import Path
import random
import shutil
import tempfile
import numpy as np
import torch


def rng_state():
    return {"python": random.getstate(), "numpy": np.random.get_state(), "torch": torch.get_rng_state(),
            "cuda": torch.cuda.get_rng_state_all() if torch.cuda.is_available() else None}


def restore_rng(state):
    random.setstate(state["python"])
    np.random.set_state(state["numpy"])
    torch.set_rng_state(state["torch"])
    if state.get("cuda") is not None and torch.cuda.is_available():
        torch.cuda.set_rng_state_all(state["cuda"])


def hashes(env, config):
    data = {k: getattr(env, k) for k in ("schema_hash", "task_graph_hash", "duration_model_hash", "config_hash")}
    data["algorithm_config_hash"] = hashlib.sha256(json.dumps(config, sort_keys=True).encode()).hexdigest()
    return data


def validate_hashes(saved, current):
    different = [k for k, v in current.items() if saved.get(k) != v]
    if different:
        raise ValueError("CHECKPOINT_VERSION_MISMATCH: " + ", ".join(different))


def atomic_torch_save(payload, path):
    path = Path(path)
    path.parent.mkdir(parents=True, exist_ok=True)
    fd, temporary = tempfile.mkstemp(prefix=path.name + ".", suffix=".tmp", dir=path.parent)
    try:
        with os.fdopen(fd, "wb") as f:
            torch.save(payload, f)
            f.flush()
            os.fsync(f.fileno())
        os.replace(temporary, path)
    finally:
        if os.path.exists(temporary):
            os.unlink(temporary)


def atomic_json(payload, path):
    path = Path(path)
    path.parent.mkdir(parents=True, exist_ok=True)
    fd, temporary = tempfile.mkstemp(prefix=path.name + ".", suffix=".tmp", dir=path.parent)
    try:
        with os.fdopen(fd, "w", encoding="utf-8") as f:
            json.dump(payload, f, ensure_ascii=False, indent=2)
            f.flush()
            os.fsync(f.fileno())
        os.replace(temporary, path)
    finally:
        if os.path.exists(temporary):
            os.unlink(temporary)


def preserve_checkpoint(latest, version):
    """Give the final checkpoint a stable name before the next atomic latest write."""
    try:
        os.link(latest, version)
    except FileExistsError:
        raise
    except OSError:
        # A filesystem without hard links still keeps the version inside runs.
        # Exclusive creation prevents overwriting a previous session's model.
        with latest.open("rb") as source, version.open("xb") as target:
            try:
                shutil.copyfileobj(source, target)
            except OSError:
                target.close()
                version.unlink()
                raise


def load_checkpoint(path, expected_hashes=None):
    # Only load project-owned locally generated bundles, never untrusted downloads.
    payload = torch.load(Path(path), map_location="cpu", weights_only=False)
    if payload.get("checkpoint_format") != "central_scheduler_v1":
        raise ValueError("UNKNOWN_CHECKPOINT_FORMAT")
    if expected_hashes:
        validate_hashes(payload["hashes"], expected_hashes)
    return payload


def find_run(root, run_id):
    base = (Path(root) / "runs").resolve()
    matches = [p.parent for p in base.glob("**/run.json") if p.parent.name == run_id]
    if len(matches) != 1:
        raise ValueError(f"Expected one run named {run_id}, found {len(matches)}")
    return matches[0]
