"""Place the official licensed MATLAB Action inside the real Windows watchdog."""

import argparse
import json
import os
from pathlib import Path
import shutil

import gate_b_windows


MIB = 1024**2


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("action_bundle", type=Path)
    parser.add_argument("output", type=Path)
    args = parser.parse_args()
    assert os.environ.get("GITHUB_ACTIONS") == "true" and os.environ.get("RUNNER_ENVIRONMENT") == "github-hosted"
    assert args.action_bundle.is_file(), "The official run-command bundle was not installed"
    node = shutil.which("node")
    assert node, "Node is required by the official MATLAB Action"
    args.output.mkdir(parents=True, exist_ok=False)
    repo = Path.cwd()
    results = {}
    for case, extra, expected, duration in (
        ("ordinary", "", ("EXITED", 0), 120),
        ("timeout", "pause(180);", ("TIMEOUT", None), 45),
    ):
        folder = (args.output / case).resolve()
        folder.mkdir()
        marker = folder / "runtime.txt"
        path = marker.as_posix().replace("'", "''")
        os.environ["INPUT_COMMAND"] = (
            f"assert(strcmp(version('-release'),'2025b')); "
            f"writelines(string(version),'{path}'); {extra}"
        )
        os.environ["INPUT_STARTUP-OPTIONS"] = ""
        os.environ["INPUT_GENERATE-SUMMARY"] = "false"
        progress = {}

        def report(status, **fields):
            progress.update(status=status, **fields)

        outcome = gate_b_windows.run(
            [node, str(args.action_bundle.resolve())], repo, folder, duration,
            3072 * MIB, 2048 * MIB, report, minimum_start_bytes=5120 * MIB,
        )
        results[case] = {"outcome": outcome, "watchdog": progress, "matlab_started": marker.is_file()}
        (args.output / "verification.json").write_text(json.dumps(results, indent=2), encoding="utf-8")
        assert outcome == expected, f"{case} returned {outcome}; see the supervised action logs"
        assert marker.is_file() and progress.get("tree_exit_confirmed"), f"{case} did not start and cleanly terminate"
        print(f"{case}: actual MATLAB started, {outcome[0]}, tree termination confirmed", flush=True)


if __name__ == "__main__":
    main()
