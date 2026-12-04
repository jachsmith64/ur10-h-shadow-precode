"""Run the H-group receipt and fake-device checks on an isolated archive copy."""

from __future__ import annotations

import argparse
import datetime
import hashlib
import json
import os
from pathlib import Path, PurePosixPath
import shutil
import subprocess
import sys
import tempfile
import uuid
import zipfile


PROGRAMS = {
    "field_probes.py": "independent_probes.json",
    "check_stop_dispatch.py": "slow_control_probe.json",
    "check_ui_profile.py": "ui_profile_probe.json",
    "check_fov.py": "frame_probe.json",
    "check_command_log.py": "verified_counts.json",
}
RECEIPTS = {
    "审核证据/YZ/actual_72_commands_both_scales.json",
    "审核证据/YZ/流程/full_YZ_A_B_receipt.json",
}


def prepare_copy(archive: Path, working: Path) -> None:
    probes = Path(__file__).resolve().parent / "review_probes"
    for name in PROGRAMS:
        shutil.copy2(probes / name, working / name)
    with zipfile.ZipFile(archive) as source:
        for entry in source.infolist():
            path = PurePosixPath(entry.filename)
            if entry.is_dir() or not path.parts:
                continue
            if path.is_absolute() or ".." in path.parts or "\\" in entry.filename or ":" in entry.filename:
                raise ValueError(f"Invalid archive member {entry.filename!r}")
            if path.parts[0] == "工程" and len(path.parts) > 1:
                target = working.joinpath("candidate", *path.parts[1:])
            elif path.as_posix() in RECEIPTS:
                target = working.joinpath("source", *path.parts)
            else:
                continue
            target.parent.mkdir(parents=True, exist_ok=True)
            with source.open(entry) as incoming, target.open("xb") as outgoing:
                shutil.copyfileobj(incoming, outgoing)
    if not (working / "candidate" / "tests" / "yz_fixtures.py").is_file():
        raise ValueError("工程中缺少本次假柜测试所用的 tests/yz_fixtures.py")
    for name in RECEIPTS:
        if not (working / "source" / name).is_file():
            raise ValueError(f"开发审核包缺少命令回执 {name}")


def run_probes(working: Path, output: Path) -> bool:
    environment = dict(os.environ, PYTHONUTF8="1", PYTHONDONTWRITEBYTECODE="1", MPLBACKEND="Agg")
    observation_errors = []
    for script, result_name in PROGRAMS.items():
        print(f"运行 {script}", flush=True)
        result = subprocess.run(
            [sys.executable, "-B", str(working / script)],
            cwd=working, env=environment, capture_output=True, encoding="utf-8", errors="replace",
        )
        (output / (Path(script).stem + ".log")).write_text(
            result.stdout + "\n" + result.stderr, encoding="utf-8"
        )
        try:
            if result.returncode:
                raise ValueError(f"脚本退出码 {result.returncode}")
            if script == "check_command_log.py":
                data = json.loads(result.stdout)
            else:
                data = json.loads((working / result_name).read_text(encoding="utf-8"))
            (output / result_name).write_text(
                json.dumps(data, ensure_ascii=False, indent=2) + "\n", encoding="utf-8"
            )
            if script == "field_probes.py":
                for case, fields in data.items():
                    if "unexpected" in fields:
                        observation_errors.append(f"{script} / {case} 返回了未预期异常")
        except (ValueError, OSError) as error:
            observation_errors.append(f"{script}：{error}")
    for message in observation_errors:
        print(message, file=sys.stderr)
    return not observation_errors


def main() -> int:
    parser = argparse.ArgumentParser(description="只在副本上运行假设备与命令回执复核")
    parser.add_argument("archive", type=Path, help="包含工程和审核证据的开发审核 ZIP")
    parser.add_argument("--output", type=Path, help="新建的结果目录")
    args = parser.parse_args()
    archive = args.archive.resolve(strict=True)
    timestamp = datetime.datetime.now().strftime("%Y%m%d_%H%M%S")
    output = args.output or Path.cwd() / f"YZ_review_{timestamp}_{uuid.uuid4().hex[:6]}"
    output = output.resolve()
    output.mkdir(parents=True, exist_ok=False)
    with zipfile.ZipFile(archive) as package:
        manifest=package.read('工程/delivery_source_manifest.json')
    (output/'archive_identity.json').write_text(json.dumps(dict(archive=str(archive),sha256=hashlib.sha256(archive.read_bytes()).hexdigest(),
        source_manifest_sha256=hashlib.sha256(manifest).hexdigest(),real_hardware=False),ensure_ascii=False,indent=2),encoding='utf-8')
    print(f"结果目录 {output}", flush=True)
    with tempfile.TemporaryDirectory(prefix="H_YZ_audit_") as temporary:
        working = Path(temporary)
        prepare_copy(archive, working)
        ok = run_probes(working, output)
    print("逐项判读请参照复核说明，退出码只表示观察脚本是否完成。")
    return 0 if ok else 1


if __name__ == "__main__":
    raise SystemExit(main())
