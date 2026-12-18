#!/usr/bin/env python3
"""Run an experiment, or rebuild the results pages from the experiments' outputs.

    python experiments/run.py E01             run one experiment (its ID or full folder name)
    python experiments/run.py --all           run every experiment without saved outputs
    python experiments/run.py --report        only rebuild RESULTS.md and the index in experiments/README.md
    python experiments/run.py --check         is everything ready to commit? (the pre-commit hook runs this)

experiments/README.md describes an experiment folder, what its entry script gets, and what
it must write.
"""

import argparse
import csv
import datetime
import functools
import hashlib
import io
import json
import os
import re
import shutil
import subprocess
import sys
import tarfile
import tempfile
import time
import uuid
from pathlib import Path

EXPERIMENTS = Path(__file__).resolve().parent
ROOT = EXPERIMENTS.parent
LIB = EXPERIMENTS / "lib"
DATA = ROOT / "data"
CACHE = DATA / "cache"
RESULTS = ROOT / "RESULTS.md"
INDEX = EXPERIMENTS / "README.md"
INDEX_START, INDEX_END = "<!-- index:start -->", "<!-- index:end -->"

# Entry script name -> command; the working directory is the experiment folder
ENTRIES = {
    "main.m": lambda: [_tool("matlab"), "-batch", f"addpath('{LIB.as_posix()}'); main"],
    "main.R": lambda: [_rscript(), "--vanilla", "-e", f"source('{(LIB / 'exp.R').as_posix()}'); source('main.R')"],
}

# Only what varies from row to row: the experiment, its data and its method are in config.json
COLUMNS = {
    "params.csv": ["sensor", "axis", "term", "parameter", "value", "unit", "ci_low", "ci_high"],
    "wv.csv": ["sensor", "axis", "scale_s", "nu2", "ci_low", "ci_high", "nu2_model"],
    "fit.csv": ["sensor", "axis", "objective", "scales", "seconds"],
    "wic.csv": ["sensor", "axis", "model", "objective", "optimism", "wic", "delta_wic", "delta_mc_se"],
    "wv_cov.csv": ["sensor", "axis", "scale_s", "scale2_s", "covariance"],
    "drift.csv": ["sensor", "axis", "horizon_s", "trials", "observed_rms_deg", "datasheet_sd_deg",
                  "gmwm_sd_deg", "datasheet_coverage", "gmwm_coverage", "gmwm_log_score_gain"],
    "drift_trials.csv": ["sensor", "axis", "horizon_s", "bias_start_s", "startup_bias_dps", "drift_deg"],
    "correction.csv": ["sensor", "axis", "horizon_s", "trials", "startup_rmse_deg", "white_rmse_deg",
                       "recent_rmse_deg", "gmwm_rmse_deg", "best_baseline", "gmwm_reduction_vs_best"],
    "correction_trials.csv": ["sensor", "axis", "horizon_s", "score_start_s", "startup_error_deg",
                              "white_error_deg", "recent_error_deg", "gmwm_error_deg"],
    "attitude.csv": ["sensor", "axis", "horizon_s", "trials", "datasheet_rmse_deg", "gmwm_rmse_deg",
                     "datasheet_sd_deg", "gmwm_sd_deg", "datasheet_coverage", "gmwm_coverage", "gmwm_reduction"],
    "attitude_trials.csv": ["sensor", "axis", "horizon_s", "score_start_s", "datasheet_error_deg",
                            "gmwm_error_deg", "datasheet_sd_deg", "gmwm_sd_deg"],
    "ins.csv": ["sensor", "variant", "quantity", "segment", "trials", "rmse", "predicted_sd", "coverage"],
    "ins_trials.csv": ["sensor", "variant", "run", "run_start_s", "quantity", "flight_rmse", "outage_end_error"],
    "ins_paired.csv": ["sensor", "subset", "variant", "baseline", "quantity", "segment", "runs", "rmse_ratio",
                       "ci_low", "ci_high", "wins", "sign_test_p"],
    "ins_consistency.csv": ["sensor", "variant", "quantity", "segment", "runs", "rmse_to_sd", "ci_low", "ci_high"],
    "models.csv": ["sensor", "axis", "model", "term", "parameter", "value", "unit"],
    "wv_check.csv": ["sensor", "axis", "model", "data", "scales", "inside_simulations", "model_inside_ci",
                     "max_log10_ratio"],
}
# The candidate gyro models of E10 to E12, in report order
MODEL_LABELS = {"datasheet": "Datasheet", "allan_variance": "Allan variance", "gmwm_0gm": "GMWM WN + RW",
                "gmwm_1gm": "GMWM WN + GM + RW", "gmwm_2gm": "GMWM WN + 2 GM + RW"}
# The navigation filter's variants: the filter without a gyro model, then the candidate models
VARIANT_LABELS = {"no_gyro_model": "No gyro model", **MODEL_LABELS}
# Each experiment writes at least one of these
MAIN_OUTPUTS = ("params.csv", "drift.csv", "correction.csv", "attitude.csv", "ins.csv", "models.csv")
# One unit per quantity and sensor, so results compare without conversions (see experiments/README.md)
UNITS = {
    "gyro": {"density": "mdps/sqrt(Hz)", "tc": "s", "std": "mdps", "K": "mdps/sqrt(s)", "nu2": "mdps^2"},
    "accel": {"density": "ug/sqrt(Hz)", "tc": "s", "std": "ug", "K": "ug/sqrt(s)", "nu2": "ug^2"},
}


class ExperimentError(Exception):
    pass


def _tool(name: str) -> str:
    path = shutil.which(name)
    if not path:
        raise ExperimentError(f"{name} is not on PATH")
    return path


def _rscript() -> str:
    """Rscript from PATH, or else from the R install the Windows registry names (the R installer
    does not add itself to PATH)."""
    path = shutil.which("Rscript")
    if path:
        return path
    if sys.platform == "win32":
        import winreg
        for hive in (winreg.HKEY_CURRENT_USER, winreg.HKEY_LOCAL_MACHINE):
            try:
                with winreg.OpenKey(hive, r"SOFTWARE\R-core\R") as key:
                    exe = Path(winreg.QueryValueEx(key, "InstallPath")[0]) / "bin" / "Rscript.exe"
                if exe.is_file():
                    return str(exe)
            except OSError:
                pass
    raise ExperimentError("Rscript is not on PATH, and no R install is registered")


def _git(*args: str, repo: Path = ROOT) -> str:
    env = None if repo == ROOT else _submodule_env()
    return subprocess.run(["git", *args], cwd=repo, capture_output=True, text=True, check=True,
                          env=env).stdout.strip()


@functools.cache
def _submodule_env() -> dict:
    """The environment for git in a submodule, without the variables that tie git to one
    repository, as git itself runs commands in submodules. Git sets some of them while it runs a
    hook, such as GIT_INDEX_FILE for pre-commit, and they would point git in the submodule at
    this repository's index."""
    local = subprocess.run(["git", "rev-parse", "--local-env-vars"], capture_output=True, text=True,
                           check=True).stdout.split()
    keep = {"GIT_CONFIG_PARAMETERS", "GIT_CONFIG_COUNT"}  # git -c options, which submodules inherit
    return {k: v for k, v in os.environ.items() if k not in local or k in keep}


def _is_submodule(path: Path) -> bool:
    return path != ROOT and (path / ".git").exists()


def _submodule_state(path: Path) -> str:
    """A submodule's checked-out commit, with -dirty when its files differ from that commit."""
    commit = _git("rev-parse", "HEAD", repo=path)
    return commit + ("-dirty" if _git("status", "--porcelain", repo=path) else "")


def _sha256(path: Path) -> str:
    h = hashlib.sha256()
    with open(path, "rb") as f:
        for chunk in iter(lambda: f.read(1 << 20), b""):
            h.update(chunk)
    return h.hexdigest()


def _text_sha256(path: Path) -> str:
    """SHA-256 of a text file with CRLF read as LF, so git's line-ending conversion on checkout
    does not look like a change."""
    return hashlib.sha256(path.read_bytes().replace(b"\r\n", b"\n")).hexdigest()


def _rel(path: Path) -> str:
    return path.relative_to(ROOT).as_posix()


def _exp_id(exp: Path) -> str:
    return exp.name.split("-")[0]


def _config(exp: Path) -> dict:
    return json.loads((exp / "config.json").read_text(encoding="utf-8"))


def _run_info(exp: Path) -> dict | None:
    path = exp / "out" / "run.json"
    return json.loads(path.read_text(encoding="utf-8")) if path.is_file() else None


# ---- Data ----

def datasets() -> dict:
    """The rows of the table in data/README.md, by the Dataset column."""
    rows, header = {}, None
    for line in (DATA / "README.md").read_text(encoding="utf-8").splitlines():
        if not line.startswith("|"):
            header = None
            continue
        cells = [c.strip().strip("`") for c in line.strip().strip("|").split("|")]
        if header is None:
            header = [c.lower() for c in cells]
        elif not set(line) <= set("|-: "):
            row = dict(zip(header, cells))
            if row.get("dataset"):
                rows[row["dataset"]] = row
    return rows


def prepare_data(cfg: dict) -> Path:
    """Checks the dataset against data/README.md and decodes its window once into data/cache/."""
    name = cfg["dataset"]
    row = datasets().get(name)
    if row is None:
        raise ExperimentError(f"dataset {name} is not in data/README.md")
    path = DATA / row["file"]
    if not path.is_file():
        raise ExperimentError(f"{_rel(path)} is missing: see data/README.md for how to get it")
    sha = _sha256(path)
    if sha != row["sha-256"]:
        raise ExperimentError(f"{_rel(path)} does not match its SHA-256 in data/README.md")

    window_s = [h * 3600 for h in cfg["window_h"]] if "window_h" in cfg else [0, float("inf")]
    tag = "all" if "window_h" not in cfg else "-".join(f"{w:g}" for w in window_s)
    head_path = CACHE / f"{name}_{tag}.json"
    if head_path.is_file():
        header = json.loads(head_path.read_text(encoding="utf-8"))
        if "seq" in header and header.get("source_sha256") == sha and (CACHE / header["samples_file"]).is_file():
            return head_path

    print(f"[*] Decoding {path.name}, window {tag} s, into {_rel(CACHE)}/")
    from gmwm.stream import write_dataset
    try:
        write_dataset(path, head_path, window_s, dataset=name, source_sha256=sha)
    except ValueError as exc:
        raise ExperimentError(str(exc)) from exc
    return head_path


# ---- R packages from submodules ----

def prepare_r_package(path: Path):
    """Installs the R package in submodule path, built from its checked-out commit, unless the
    installed one already is. The install records the commit as RemoteSha in its DESCRIPTION,
    which exp_package() in lib/exp.R checks before main.R uses it."""
    state = _submodule_state(path)
    if state.endswith("-dirty"):
        raise ExperimentError(f"{_rel(path)} has local changes; commit them in the submodule, or revert them, "
                              "so the run names the exact code it used")
    desc = (path / "DESCRIPTION").read_text(encoding="utf-8")
    package = re.search(r"^Package:\s*(\S+)", desc, re.MULTILINE).group(1)
    rscript = _rscript()
    probe = f"cat(tryCatch(packageDescription('{package}')$RemoteSha, error = function(e) ''))"
    installed = subprocess.run([rscript, "--vanilla", "-e", probe], capture_output=True, text=True).stdout.strip()
    if installed == state:
        return

    print(f"[*] Building R package {package} from {_rel(path)} at {state[:7]}; the first build takes a few minutes")
    with tempfile.TemporaryDirectory() as tmp:
        archive = subprocess.run(["git", "archive", "--format=tar", "HEAD"], cwd=path, capture_output=True,
                                 check=True, env=_submodule_env()).stdout
        src = Path(tmp) / package
        src.mkdir()
        with tarfile.open(fileobj=io.BytesIO(archive)) as tar:
            # The data filter (Python 3.12, and 3.10.12 on) refuses links and paths out of src
            tar.extractall(src, **({"filter": "data"} if hasattr(tarfile, "data_filter") else {}))
        url = _git("config", "-f", ".gitmodules", f"submodule.{_rel(path)}.url")
        with open(src / "DESCRIPTION", "a", encoding="utf-8", newline="\n") as f:
            f.write(("" if desc.endswith("\n") else "\n") + f"RemoteType: git\nRemoteUrl: {url}\nRemoteSha: {state}\n")
        r = Path(rscript).with_name("R.exe" if sys.platform == "win32" else "R")
        build = subprocess.run([str(r), "CMD", "INSTALL", "--no-docs", "--no-multiarch", str(src)],
                               capture_output=True, text=True)
    if build.returncode != 0:
        raise ExperimentError(f"R CMD INSTALL of {package} failed:\n{build.stdout[-3000:]}{build.stderr[-3000:]}")
    print(f"[+] Installed {package} at {state[:7]}")


# ---- What a run depends on ----

def named_paths(exp: Path) -> set[Path]:
    """Collect the files, source trees and submodules used by this run."""
    paths = {exp / "config.json", ROOT / "tools/gmwm/stream.py"}
    for entry in ENTRIES:
        script = exp / entry
        if script.is_file():
            paths.add(script)
            paths.update(LIB.glob("*" + script.suffix))
            text = script.read_text(encoding="utf-8")
            paths.update(ROOT / p for p in re.findall(r"""exp_path\(\s*["']([^"']+)["']""", text))

    if (exp / "main.m").is_file():
        paths.add(ROOT / "matlab/read_imu_log.m")
    return paths


def inputs(exp: Path) -> dict:
    """Pin code and configuration by content, submodules by commit and data by declared checksum."""
    found = {}
    for root in sorted(named_paths(exp)):
        if _is_submodule(root):
            found[_rel(root)] = _submodule_state(root)
            continue
        files = [root] if root.is_file() else sorted(root.rglob("*"))
        for path in files:
            if path.is_file() and "__pycache__" not in path.parts and path.suffix not in (".asv", ".pyc"):
                found[_rel(path)] = _text_sha256(path)
    row = datasets().get(_config(exp).get("dataset"))
    if row:
        found[f"data/{row['file']}"] = row["sha-256"]
    return found


def input_changes(exp: Path, info: dict) -> list[str]:
    """Paths whose checked-out contents differ from the recorded run's inputs."""
    recorded = info.get("inputs", {})
    now = inputs(exp)
    return sorted(p for p in set(now) | set(recorded) if now.get(p) != recorded.get(p))


# ---- Running ----

def find_experiment(name: str) -> Path:
    matches = [p for p in EXPERIMENTS.iterdir() if p.is_dir() and (p.name == name or p.name.startswith(name + "-"))]
    if len(matches) != 1:
        raise ExperimentError(f"no single experiment folder matches {name!r}")
    return matches[0]


def all_experiments() -> list[Path]:
    return sorted(p for p in EXPERIMENTS.iterdir() if (p / "config.json").is_file())


def check_outputs(out: Path):
    """Every output has the agreed columns and units, so the report can compare it with the others."""
    if not any((out / name).is_file() for name in MAIN_OUTPUTS):
        raise ExperimentError(f"the run wrote none of {', '.join(MAIN_OUTPUTS)}")
    for name, columns in COLUMNS.items():
        path = out / name
        if not path.is_file():
            continue
        with open(path, newline="", encoding="utf-8") as f:
            reader = csv.DictReader(f)
            if reader.fieldnames != columns:
                raise ExperimentError(f"{name} columns are {reader.fieldnames}, expected {columns}")
            rows = list(reader)
        if not rows:
            raise ExperimentError(f"{name} is empty")
        for r in rows:
            units = UNITS.get(r["sensor"])
            if units is None:
                raise ExperimentError(f"{name}: unknown sensor {r['sensor']!r}")
            if name in ("params.csv", "models.csv") and units.get(r["parameter"]) != r["unit"]:
                raise ExperimentError(f"{name}: {r['sensor']} {r['parameter']} in {r['unit']!r}, "
                                      f"expected {units.get(r['parameter'])!r}")


def run(exp: Path):
    out = exp / "out"
    if out.exists():
        raise ExperimentError(f"{_rel(out)} already exists. Use a new experiment ID for another run.")

    cfg = _config(exp)
    if cfg.get("status") not in ("draft", "final"):
        raise ExperimentError("config.json status must be draft or final")
    final = cfg["status"] == "final"
    entries = [e for e in ENTRIES if (exp / e).is_file()]
    if len(entries) != 1:
        raise ExperimentError(f"{exp.name} needs exactly one entry script of {', '.join(ENTRIES)}")
    entry = entries[0]

    used = inputs(exp)
    if final:
        local = [p for p in used if not p.startswith("data/")]
        if _git("status", "--porcelain", "--", *local):
            raise ExperimentError("a final run needs its config and code committed, so a commit holds exactly "
                                  "what it ran; commit them first")

    head_path = prepare_data(cfg)
    if entry == "main.R":
        for path in named_paths(exp):
            if _is_submodule(path) and (path / "DESCRIPTION").is_file():
                prepare_r_package(path)

    stage_root = exp / "out.tmp"
    stage_root.mkdir(exist_ok=True)
    # The published directory keeps its staging permissions. Inherit the
    # workspace ACL rather than using a private temporary directory.
    stage = stage_root / uuid.uuid4().hex
    stage.mkdir()
    env = {**os.environ, "EXP_ID": _exp_id(exp), "EXP_ROOT": str(ROOT),
           "EXP_CONFIG": str(exp / "config.json"), "EXP_DATA": str(head_path), "EXP_OUT": str(stage)}

    print(f"[*] {exp.name}: {entry}, {cfg['status']} run")
    start = time.monotonic()
    with open(stage / "log.txt", "w", encoding="utf-8") as log:
        proc = subprocess.Popen(ENTRIES[entry](), cwd=exp, env=env, stdout=subprocess.PIPE,
                                stderr=subprocess.STDOUT)
        for raw in proc.stdout:
            line = raw.decode("utf-8", errors="replace").rstrip("\r\n")
            print(f"    {line}")
            log.write(line + "\n")
        proc.wait()
    seconds = time.monotonic() - start
    if proc.returncode != 0:
        raise ExperimentError(f"{entry} failed (exit {proc.returncode}); its output is in {_rel(stage)}/log.txt")

    check_outputs(stage)

    run_info = {
        "date": datetime.datetime.now().astimezone().isoformat(timespec="seconds"),
        "seconds": round(seconds, 1),
        "base_commit": _git("rev-parse", "HEAD"),
        "inputs": used,
    }
    (stage / "run.json").write_text(json.dumps(run_info, indent=2) + "\n", encoding="utf-8", newline="\n")

    try:
        stage.rename(out)
    except OSError as e:
        if out.exists():
            raise ExperimentError(f"{_rel(out)} appeared during this run. Use a new experiment ID.") from e
        raise
    print(f"[+] {exp.name}: done in {seconds:.0f} s, outputs in {_rel(out)}/")


# ---- Report ----

def _read_csv(path: Path) -> list[dict]:
    if not path.is_file():
        return []
    with open(path, newline="", encoding="utf-8") as f:
        return list(csv.DictReader(f))


def _num(text: str) -> str:
    try:
        return f"{float(text):.3g}"
    except ValueError:
        return text


def _readme_facts(exp: Path) -> tuple[str, str]:
    """The experiment README's title and its **Conclusion:** line."""
    title, conclusion = exp.name, ""
    readme = exp / "README.md"
    if readme.is_file():
        for line in readme.read_text(encoding="utf-8").splitlines():
            if line.startswith("# ") and title == exp.name:
                title = line[2:].strip()
            elif line.startswith("**Conclusion:**"):
                conclusion = line[len("**Conclusion:**"):].strip()
    return title, conclusion


def _window(cfg: dict) -> str:
    return f"{cfg['window_h'][0]:g} to {cfg['window_h'][1]:g} h" if "window_h" in cfg else "whole log"


def build_report() -> tuple[str, str]:
    """RESULTS.md and experiments/README.md as they should read, from every experiment's out/."""
    runs = []
    for exp in all_experiments():
        cfg, info = _config(exp), _run_info(exp)
        current = info is not None and not input_changes(exp, info)
        runs.append((exp, cfg, info, current, _read_csv(exp / "out/params.csv"), _read_csv(exp / "out/fit.csv")))

    # Index
    rows = ["| ID | Experiment | Data | Status | Last run | Conclusion |", "| --- | --- | --- | --- | --- | --- |"]
    for exp, cfg, info, current, _, _ in runs:
        title, conclusion = _readme_facts(exp)
        last = f"{info['date'][:10]}, {'current' if current else 'historical inputs'}" if info else "not run"
        wic = _read_csv(exp / "out/wic.csv")
        if wic:
            winners = {axis: choices[0]["model"] for axis, choices in _wic_rankings(wic).items()}
            if len(set(winners.values())) == 1:
                conclusion = f"WIC selected {next(iter(winners.values()))} on every axis."
            else:
                conclusion = "WIC selections by axis are in RESULTS.md."
        drift = _read_csv(exp / "out/drift.csv")
        if drift:
            wins = sum(float(r["gmwm_log_score_gain"]) > 0 for r in drift)
            conclusion = f"GMWM improved the drift prediction score in {wins} of {len(drift)} axis–horizon comparisons."
        correction = _read_csv(exp / "out/correction.csv")
        if correction:
            wins = sum(float(r["gmwm_reduction_vs_best"]) > 0 for r in correction)
            conclusion = f"GMWM beat every baseline in {wins} of {len(correction)} axis–horizon comparisons."
        attitude = _read_csv(exp / "out/attitude.csv")
        if attitude:
            wins = sum(float(r["gmwm_reduction"]) > 0 for r in attitude)
            cover = {m: [float(r[f"{m}_coverage"]) for r in attitude] for m in ("gmwm", "datasheet")}
            conclusion = (f"The GMWM gyro model reduced attitude RMSE in {wins} of {len(attitude)} axis–horizon "
                          f"comparisons. Its 95% intervals covered {min(cover['gmwm']):.0%} to "
                          f"{max(cover['gmwm']):.0%} of windows, the datasheet model's "
                          f"{min(cover['datasheet']):.0%} to {max(cover['datasheet']):.0%}.")
        ins = {(r["variant"], r["quantity"], r["segment"]): r for r in _read_csv(exp / "out/ins.csv")}
        if ins:
            tilt = [ins.get((v, "tilt_deg", "flight")) for v in ("gmwm", "datasheet")]
            pos = [ins.get((v, "horizontal_position_m", "outage_end")) for v in ("gmwm", "datasheet")]
            cover = {v: [float(r["coverage"]) for (w, _, _), r in ins.items() if w == v] for v in ("gmwm", "datasheet")}
            if all(tilt) and all(pos) and all(cover.values()):
                conclusion = (f"GMWM gyro model against the datasheet's in the same filter: tilt RMSE "
                              f"{_num(tilt[0]['rmse'])}° against {_num(tilt[1]['rmse'])}°, horizontal position at "
                              f"the end of the GNSS outage {_num(pos[0]['rmse'])} m against {_num(pos[1]['rmse'])} m. "
                              f"Its 95% regions covered {min(cover['gmwm']):.0%} to {max(cover['gmwm']):.0%} of "
                              f"samples, the datasheet model's {min(cover['datasheet']):.0%} to "
                              f"{max(cover['datasheet']):.0%}.")
            if all((v, "tilt_deg", "flight") in ins for v in MODEL_LABELS):
                parts = []
                for v, label in MODEL_LABELS.items():
                    cover = [float(r["coverage"]) for (w, _, _), r in ins.items() if w == v]
                    parts.append(f"{label} {_num(ins[(v, 'tilt_deg', 'flight')]['rmse'])}° "
                                 f"({min(cover):.0%} to {max(cover):.0%})")
                conclusion = ("Tilt RMSE over the climb, and 95% coverage over every quantity, by gyro model: "
                              + "; ".join(parts) + ".")
        paired = [r for r in _read_csv(exp / "out/ins_paired.csv") if r["subset"] == "all"
                  and (r["quantity"], r["segment"]) == (cfg.get("primary_quantity"), cfg.get("primary_segment"))
                  and r["baseline"] in cfg.get("primary_baselines", [])]
        if paired:
            parts = [f"{VARIANT_LABELS.get(r['baseline'], r['baseline'])} ×{float(r['rmse_ratio']):.3f} "
                     f"[{float(r['ci_low']):.3f}, {float(r['ci_high']):.3f}], lower in {r['wins']} of {r['runs']} runs"
                     for r in paired]
            conclusion = (f"{VARIANT_LABELS.get(paired[0]['variant'], paired[0]['variant'])} against the other gyro "
                          f"models in the same filter, {_PAIRED_WHAT.get(paired[0]['quantity'], paired[0]['quantity'])} "
                          f"RMSE {'over the climb' if paired[0]['segment'] == 'flight' else 'at the end of the outage'}"
                          f", with {float(cfg['confidence']):.0%} bootstrap intervals over runs: " + "; ".join(parts) + ".")
        checks = [r for r in _read_csv(exp / "out/wv_check.csv") if r["data"] == "fit"]
        if checks:
            parts = []
            for v, label in MODEL_LABELS.items():
                rows_v = [r for r in checks if r["model"] == v]
                if rows_v:
                    inside = sum(int(r["inside_simulations"]) for r in rows_v)
                    total = sum(int(r["scales"]) for r in rows_v)
                    parts.append(f"{label} {inside} of {total}")
            conclusion = (f"Scales where the log's wavelet variance lies within {cfg['simulations']} series simulated from the model, "
                          "over the three axes: " + "; ".join(parts) + ".")
        rows.append(f"| [{_exp_id(exp)}]({exp.name}/) | {title} | {cfg['dataset']}, {_window(cfg)} | {cfg['status']} "
                    f"| {last} | {conclusion} |")
    text = INDEX.read_text(encoding="utf-8")
    a, b = text.index(INDEX_START) + len(INDEX_START), text.index(INDEX_END)
    index = text[:a] + "\n" + "\n".join(rows) + "\n" + text[b:]

    # Results: one section per dataset, window and sensor; one column per experiment
    groups = {}
    for exp, cfg, info, current, params, fits in runs:
        for r in params + fits:
            key = (cfg["dataset"], _window(cfg), r["sensor"])
            col = groups.setdefault(key, {}).setdefault(exp, {"cfg": cfg, "current": current, "params": [], "fits": []})
            col["params" if "term" in r else "fits"].append(r)

    lines = ["# Results", "",
             "Generated by `python experiments/run.py --report` from each experiment's `out/`; do not edit by hand.",
             "How the experiments run, and the units: [experiments/README.md](experiments/README.md).", ""]
    for (dataset, window, sensor), cols in sorted(groups.items()):
        exps = sorted(cols)
        lines += [f"## {dataset}, {window}: {sensor}", ""]
        heads = []
        for exp in exps:
            c = cols[exp]
            note = "" if c["cfg"]["status"] == "final" and c["current"] else \
                " (historical inputs)" if not c["current"] else " (draft)"
            heads.append(f"[{_exp_id(exp)}](experiments/{exp.name}/) {c['cfg'].get('method', '')}{note}")
        lines += ["| Axis | Term | Parameter | Unit | " + " | ".join(heads) + " |",
                  "| --- | --- | --- | --- | " + " | ".join("---:" for _ in exps) + " |"]
        keys = []
        for exp in exps:
            for r in cols[exp]["params"]:
                k = (r["axis"], r["term"], r["parameter"], r["unit"])
                if k not in keys:
                    keys.append(k)
        for k in keys:
            cells = []
            for exp in exps:
                r = next((r for r in cols[exp]["params"] if (r["axis"], r["term"], r["parameter"], r["unit"]) == k),
                         None)
                cell = ""
                if r:
                    cell = _num(r["value"])
                    if r["ci_low"] and r["ci_high"]:
                        cell += f" [{_num(r['ci_low'])}, {_num(r['ci_high'])}]"
                cells.append(cell)
            lines.append(f"| {' | '.join(k)} | " + " | ".join(cells) + " |")
        lines += ["", "| Axis | Fit | " + " | ".join(f"[{_exp_id(e)}](experiments/{e.name}/)" for e in exps) + " |",
                  "| --- | --- | " + " | ".join("---:" for _ in exps) + " |"]
        for axis in sorted({r["axis"] for exp in exps for r in cols[exp]["fits"]}):
            for field, label in (("objective", "objective"), ("scales", "scales"), ("seconds", "run time [s]")):
                cells = [next((_num(r[field]) for r in cols[exp]["fits"] if r["axis"] == axis), "") for exp in exps]
                lines.append(f"| {axis} | {label} | " + " | ".join(cells) + " |")
        lines.append("")
        for exp in exps:
            wic = [r for r in _read_csv(exp / "out/wic.csv") if r["sensor"] == sensor]
            if wic:
                lines += [f"**{_exp_id(exp)} WIC rankings**", "",
                          "| Axis | Selected model | WIC | Runner-up | ΔWIC | Monte Carlo SE of Δ |",
                          "| --- | --- | ---: | --- | ---: | ---: |"]
                for axis, choices in _wic_rankings(wic).items():
                    best = choices[0]
                    second = choices[1] if len(choices) > 1 else {"model": "", "delta_wic": "", "delta_mc_se": ""}
                    lines.append(f"| {axis} | {best['model']} | {_num(best['wic'])} | {second['model']} | "
                                 f"{_num(second['delta_wic'])} | {_num(second['delta_mc_se'])} |")
                lines.append("")
            for png in sorted((exp / "out").glob(f"{sensor}*.png")):
                lines += [f"**{_exp_id(exp)}:** `{png.name}`", "", f"![{exp.name} {png.stem}]({_rel(png)})", ""]
    reports = {"drift.csv": _drift_report, "correction.csv": _correction_report,
               "attitude.csv": _attitude_report, "ins.csv": _ins_report, "ins_paired.csv": _paired_report,
               "wv_check.csv": _model_check_report}
    for exp, cfg, *_ in runs:
        for name, render in reports.items():
            rows = _read_csv(exp / "out" / name)
            if rows:
                lines.extend(render(exp, cfg, rows))
    return "\n".join(lines), index


def _wic_rankings(rows: list[dict]) -> dict:
    axes = {}
    for row in sorted(rows, key=lambda r: (r["axis"], float(r["wic"]))):
        axes.setdefault(row["axis"], []).append(row)
    return axes


def _drift_report(exp: Path, cfg: dict, rows: list[dict]) -> list[str]:
    lines = [f"## {_exp_id(exp)} stationary gyro drift on {cfg['dataset']}, {_window(cfg)}", "",
             "Both profiles use the same startup bias in each trial. Positive log-score gain favors GMWM.",
             f"[Experiment setup]({_rel(exp / 'README.md')})", "",
             "| Axis | Horizon [s] | Trials | Observed RMS [°] | Datasheet SD [°] | GMWM SD [°] | "
             "Datasheet 95% coverage | GMWM 95% coverage | GMWM log-score gain |",
             "| --- | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: |"]
    for r in rows:
        scores = [_num(r[k]) for k in ("observed_rms_deg", "datasheet_sd_deg", "gmwm_sd_deg")]
        coverage = [f"{float(r[k]):.0%}" for k in ("datasheet_coverage", "gmwm_coverage")]
        lines.append("| " + " | ".join([r["axis"], r["horizon_s"], r["trials"], *scores, *coverage,
                                       _num(r["gmwm_log_score_gain"])]) + " |")
    lines.append("")
    return lines + _output_links(exp, (("drift_trials.csv", "Per-trial drift and startup bias"),
                                       ("gyro_drift.png", "Observed and predicted gyro drift")))


def _output_links(exp: Path, outputs: tuple) -> list[str]:
    """A link to each (file name, label) output the run wrote; images are embedded."""
    lines = []
    for name, label in outputs:
        path = exp / "out" / name
        if path.is_file():
            prefix = "!" if path.suffix == ".png" else ""
            lines += [f"{prefix}[{label}]({_rel(path)})", ""]
    return lines


def _correction_report(exp: Path, cfg: dict, rows: list[dict]) -> list[str]:
    lines = [f"## {_exp_id(exp)} stationary gyro bias correction on {cfg['dataset']}, {_window(cfg)}", "",
             "Endpoint angle RMSE in degrees. Positive reduction favors GMWM over the lowest-RMSE baseline.",
             f"[Experiment setup]({_rel(exp / 'README.md')})", "",
             "| Axis | Horizon [s] | Trials | Startup only | All reference samples | Latest reference | "
             "GMWM | Reduction vs. best baseline |",
             "| --- | ---: | ---: | ---: | ---: | ---: | ---: | ---: |"]
    for r in rows:
        rms = [_num(r[f"{name}_rmse_deg"]) for name in ("startup", "white", "recent", "gmwm")]
        reduction = f"{float(r['gmwm_reduction_vs_best']):+.1%}"
        lines.append("| " + " | ".join([r["axis"], r["horizon_s"], r["trials"], *rms, reduction]) + " |")
    lines.append("")
    return lines + _output_links(exp, (("correction_trials.csv", "Per-trial angle errors"),
                                       ("gyro_correction.png", "Gyro correction comparison")))


def _attitude_report(exp: Path, cfg: dict, rows: list[dict]) -> list[str]:
    lines = [f"## {_exp_id(exp)} attitude filter on {cfg['dataset']}, {_window(cfg)}", "",
             "Rotation accrued between zero-rate references, in degrees, by the same filter with each gyro "
             "model. Predicted SD is the filter's own. A consistent filter's 95% intervals cover about 95% "
             "of windows. Positive reduction favors GMWM.",
             f"[Experiment setup]({_rel(exp / 'README.md')})", "",
             "| Axis | Horizon [s] | Trials | Datasheet RMSE | GMWM RMSE | Datasheet predicted SD | "
             "GMWM predicted SD | Datasheet 95% coverage | GMWM 95% coverage | GMWM reduction |",
             "| --- | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: |"]
    for r in rows:
        scores = [_num(r[k]) for k in ("datasheet_rmse_deg", "gmwm_rmse_deg", "datasheet_sd_deg", "gmwm_sd_deg")]
        coverage = [f"{float(r[k]):.0%}" for k in ("datasheet_coverage", "gmwm_coverage")]
        lines.append("| " + " | ".join([r["axis"], r["horizon_s"], r["trials"], *scores, *coverage,
                                       f"{float(r['gmwm_reduction']):+.1%}"]) + " |")
    lines.append("")
    return lines + _output_links(exp, (("attitude_trials.csv", "Per-window rotations and predicted SDs"),
                                       ("attitude.png", "Accrued rotation against time without reference"),
                                       ("attitude_trials.png", "Each window's rotation about z with its 95% interval")))


_PAIRED_WHAT = {"horizontal_position_m": "horizontal position", "vertical_position_m": "vertical position",
                "velocity_mps": "velocity", "tilt_deg": "tilt", "roll_deg": "roll"}


def _paired_report(exp: Path, cfg: dict, rows: list[dict]) -> list[str]:
    """E13: one variant against each other variant, run by run, and each variant's consistency."""
    tested = VARIANT_LABELS.get(rows[0]["variant"], rows[0]["variant"])
    level = f"{float(cfg['confidence']):.0%}"
    lines = [f"## {_exp_id(exp)} {tested} against each other variant of the navigation filter", "",
             f"Ratio of {tested}'s RMSE to the other variant's on the same runs, with a {level} percentile bootstrap "
             "interval over runs; below 1 favors " + tested + ". Wins: runs where its own RMSE (or error at the end of "
             "the outage) was lower; p: two-sided sign test. `outside_pilot` leaves out the runs that overlap E12's "
             "stretch of the log.", f"[Experiment setup]({_rel(exp / 'README.md')})", "",
             "| Runs | Quantity | Segment | Against | RMSE ratio | Interval | Wins | Sign test p |",
             "| --- | --- | --- | --- | ---: | --- | ---: | ---: |"]
    for r in rows:
        lines.append(f"| {r['subset']} | {r['quantity']} | {r['segment']} | "
                     f"{VARIANT_LABELS.get(r['baseline'], r['baseline'])} | {float(r['rmse_ratio']):.3f} | "
                     f"[{float(r['ci_low']):.3f}, {float(r['ci_high']):.3f}] | {r['wins']} of {r['runs']} | "
                     f"{float(r['sign_test_p']):.2g} |")
    lines.append("")
    consistency = _read_csv(exp / "out/ins_consistency.csv")
    if consistency:
        lines += [f"RMSE over the filter's own predicted SD, with a {level} bootstrap interval over runs. A filter whose "
                  "covariance holds its errors has 1; above 1 it is overconfident.", "",
                  "| Quantity | Segment | Variant | RMSE / predicted SD | Interval |",
                  "| --- | --- | --- | ---: | --- |"]
        for r in consistency:
            lines.append(f"| {r['quantity']} | {r['segment']} | {VARIANT_LABELS.get(r['variant'], r['variant'])} | "
                         f"{float(r['rmse_to_sd']):.2f} | [{float(r['ci_low']):.2f}, {float(r['ci_high']):.2f}] |")
        lines.append("")
    return lines + _output_links(exp, (("ins_gain.png", "Full GMWM's RMSE against each other variant's"),
                                       ("ins_consistency.png", "RMSE against the filter's own predicted SD"),
                                       ("ins_climb.png", "RMS error and predicted SD through the climb")))


def _model_check_report(exp: Path, cfg: dict, rows: list[dict]) -> list[str]:
    """E10 to E12: each candidate model's parameters if the run fitted them, and how its wavelet
    variance matches a log's."""
    models = _read_csv(exp / "out/models.csv")
    fit = rows[0]["data"] == "fit"
    what = "fitted on" if fit else "against the held-out"
    lines = [f"## {_exp_id(exp)} candidate gyro models {what} {cfg['dataset']}, {_window(cfg)}", ""]
    if fit:
        lines += ["Simulations: the scales where the log's Haar wavelet variance lies within the spread of "
                  f"{cfg['simulations']} series simulated from the model (Stebler et al. 2014, Sec. V). In 95% CI: the scales where "
                  "the model's wavelet variance lies within the log's 95% interval.",
                  f"[Experiment setup]({_rel(exp / 'README.md')})", "",
                  "| Axis | Model | WN density [mdps/sqrt(Hz)] | GM terms, tc [s] / std [mdps] | RW K [mdps/sqrt(s)] | "
                  "Simulations | In 95% CI |",
                  "| --- | --- | ---: | --- | ---: | ---: | ---: |"]
    else:
        lines += ["In 95% CI: the scales where the model's wavelet variance, fitted on another log, lies within "
                  "this log's 95% interval. Max ratio: the largest factor between the two at any scale.",
                  f"[Experiment setup]({_rel(exp / 'README.md')})", "",
                  "| Axis | Model | In 95% CI | Max ratio |", "| --- | --- | ---: | ---: |"]
    for r in sorted(rows, key=lambda r: (r["axis"], list(MODEL_LABELS).index(r["model"]))):
        label = MODEL_LABELS[r["model"]]
        if not fit:
            lines.append(f"| {r['axis']} | {label} | {r['model_inside_ci']} of {r['scales']} | "
                         f"{10 ** float(r['max_log10_ratio']):.3g} |")
            continue
        p = {(m["term"], m["parameter"]): m["value"] for m in models
             if m["axis"] == r["axis"] and m["model"] == r["model"]}
        gms = sorted({t for t, _ in p if t.startswith("GM")})
        gm = ", ".join(f"{_num(p[(t, 'tc')])} / {_num(p[(t, 'std')])}" for t in gms) or "none"
        lines.append(f"| {r['axis']} | {label} | {_num(p.get(('WN', 'density'), ''))} | {gm} | "
                     f"{_num(p.get(('RW', 'K'), '0'))} | {r['inside_simulations']} of {r['scales']} | "
                     f"{r['model_inside_ci']} of {r['scales']} |")
    lines.append("")
    for png in sorted((exp / "out").glob("gyro_models*.png")):
        lines += [f"![{exp.name} {png.stem}]({_rel(png)})", ""]
    return lines


def _ins_report(exp: Path, cfg: dict, rows: list[dict]) -> list[str]:
    lines = [f"## {_exp_id(exp)} navigation filter on an emulated flight with the errors of {cfg['dataset']}, "
             f"{_window(cfg)}", "",
             "RMSE of each variant of the filter against the emulated truth, over the flight and at the end of "
             "the GNSS outage. Predicted SD is the filter's own; coverage is the share of samples inside its 95% "
             "region (chi-squared on the quantity's dimensions). A consistent filter covers about 95%.",
             f"[Experiment setup]({_rel(exp / 'README.md')})", "",
             "| Quantity | Segment | Variant | Samples | RMSE | Predicted SD | 95% coverage |",
             "| --- | --- | --- | ---: | ---: | ---: | ---: |"]
    for r in rows:
        lines.append("| " + " | ".join([r["quantity"], r["segment"], r["variant"], r["trials"], _num(r["rmse"]),
                                       _num(r["predicted_sd"]), f"{float(r['coverage']):.0%}"]) + " |")
    lines.append("")
    return lines + _output_links(exp, (("ins_trials.csv", "Per-run errors"), ("ins.png", "Errors through one run")))


def report():
    """Rebuilds RESULTS.md and the index in experiments/README.md."""
    results, index = build_report()
    RESULTS.write_text(results, encoding="utf-8", newline="\n")
    INDEX.write_text(index, encoding="utf-8", newline="\n")
    print(f"[+] Rebuilt {_rel(RESULTS)} and the index in {_rel(INDEX)}")


def check() -> bool:
    """Check the run records, their experiment files, and the generated results pages."""
    errors, warnings = [], []
    for exp in all_experiments():
        title, conclusion = _readme_facts(exp)
        if not title.startswith(f"{_exp_id(exp)}:"):
            errors.append(f"{exp.name}: README.md needs a title line '# {_exp_id(exp)}: ...'")
        if not conclusion:
            errors.append(f"{exp.name}: README.md needs a line starting with **Conclusion:**")
        final = _config(exp).get("status") == "final"
        info = _run_info(exp)
        if info is None:
            (errors if final else warnings).append(f"{exp.name}: no recorded run")
            continue
        if "inputs" not in info:
            errors.append(f"{exp.name}: run.json has no inputs")
            continue
        local = [p for p in input_changes(exp, info) if p.startswith(_rel(exp) + "/")]
        if local:
            errors.append(f"{exp.name}: recorded experiment files changed: {', '.join(local)}. "
                          "Restore them and use a new experiment ID.")

    results, index = build_report()
    on_disk = RESULTS.read_text(encoding="utf-8") if RESULTS.is_file() else ""
    if results != on_disk or index != INDEX.read_text(encoding="utf-8"):
        errors.append("RESULTS.md or the index in experiments/README.md is out of date. "
                      "Rebuild: python experiments/run.py --report")

    for e in errors:
        print(f"[!] {e}")
    for w in warnings:
        print(f"[~] {w}")
    if errors:
        print(f"[!] Experiments: {len(errors)} problem(s) block a commit")
    else:
        print("[+] Experiments: ready to commit" + (f", with {len(warnings)} warning(s) on drafts" if warnings else ""))
    return not errors


def main():
    parser = argparse.ArgumentParser(description="Run experiments and rebuild the results pages")
    parser.add_argument("experiment", nargs="?", help="Experiment ID (E01) or folder name")
    parser.add_argument("--all", action="store_true", help="Run experiments without saved outputs")
    parser.add_argument("--report", action="store_true", help="Only rebuild RESULTS.md and the index")
    parser.add_argument("--check", action="store_true", help="Only check that everything is ready to commit")
    args = parser.parse_args()
    if not (args.experiment or args.all or args.report or args.check):
        parser.error("name an experiment, or pass --all, --report or --check")

    sys.stdout.reconfigure(line_buffering=True)
    if args.check:
        sys.exit(0 if check() else 1)
    try:
        if not args.report:
            pending = ([e for e in all_experiments() if not (e / "out").exists()] if args.all
                       else [find_experiment(args.experiment)])
            for exp in pending:
                run(exp)
        report()
    except ExperimentError as e:
        print(f"[!] {e}")
        sys.exit(1)


if __name__ == "__main__":
    main()
