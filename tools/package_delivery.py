"""Assemble and verify a portable delivery from public, checked inputs."""

import argparse
import hashlib
import json
from pathlib import Path
import shutil
import subprocess
import zipfile


EVENTS = ("acceleration", "skidpad", "autocross", "endurance")
MODELS = {
    "reduced": ("FS_EV.slx",),
    "native": ("FS_EV_Detailed.slx", "FS_EV_Detailed_Full.slx"),
}
ROOT_FILES = {"README.md", "THIRD_PARTY_NOTICES.md"}
SOURCE_SUFFIXES = {
    "+fsd": {".m"},
    "kernels": {".m"},
    "config": {".csv", ".json", ".md"},
    "docs": {".md"},
    "examples": {".mat", ".png", ".csv", ".json", ".md"},
    "tools": {".m", ".py", ".sh"},
    "tests": {".m", ".csv", ".md"},
}


def digest(path):
    with path.open("rb") as stream:
        return hashlib.file_digest(stream, "sha256").hexdigest()


def archive_members(folder):
    return sorted(file for file in folder.rglob("*") if file.is_file())


def copy_file(source, target):
    if not source.is_file() or source.is_symlink():
        raise ValueError(f"Missing or invalid delivery input: {source}")
    target.parent.mkdir(parents=True, exist_ok=True)
    shutil.copyfile(source, target)


def find_artifact(root, name):
    matches = list(root.rglob(name))
    if len(matches) != 1:
        raise ValueError(f"Expected a single {name} in {root}")
    return matches[0]


def stage(repo, artifacts, output):
    tracked = subprocess.check_output(["git", "-C", str(repo), "ls-files", "-z"]).decode("utf-8").split("\0")
    output.mkdir(parents=True, exist_ok=False)
    for name in filter(None, tracked):
        path = Path(name)
        in_root = len(path.parts) == 1 and (name in ROOT_FILES or name.startswith("fs_") and path.suffix == ".m")
        if in_root or path.suffix in SOURCE_SUFFIXES.get(path.parts[0], ()):
            copy_file(repo / path, output / path)
    for kind, names in MODELS.items():
        bundle = artifacts / f"MATLAB-delivery-models-{kind}"
        for name in names:
            copy_file(find_artifact(bundle, name), output / "models" / name)
    for example in (*EVENTS, "native-acceleration"):
        event = "acceleration" if example == "native-acceleration" else example
        bundle = artifacts / f"MATLAB-delivery-event-{event}"
        if example == "native-acceleration":
            bundle = find_artifact(artifacts / "MATLAB-delivery-models-native", "native-example")
        target = output / "examples" / "competition" / example
        score = json.loads(find_artifact(bundle, "score.json").read_text(encoding="utf-8"))
        if score["status"] != "COMPLETE" or score["event"] != event:
            raise ValueError(f"Unaccepted example: {event}")
        required = ("event.json", "score.json", "trace.csv", "replay.mat")
        if event != "acceleration":
            required += ("route.csv",)
        for name in required:
            copy_file(find_artifact(bundle, name), target / name)
        for key, name in (("trace_sha256", "trace.csv"), ("event_sha256", "event.json")):
            if digest(target / name) != score[key]:
                raise ValueError(f"Example {event} {name} differs from independent scoring")
    study = find_artifact(artifacts / "MATLAB-delivery-workbench", "example-study")
    for file in archive_members(study):
        copy_file(file, output / "examples" / "design-study" / file.relative_to(study))
    if not (output / "docs" / "QUICK_START.md").is_file():
        raise ValueError("Missing R2025b quick start")
    (output / "START_HERE.md").write_text(
        "# FS EV for MATLAB R2025b\n\n"
        "Open the included MATLAB Project or set Current Folder to this directory. "
        "Run `fs_workbench` in MATLAB.\n\n"
        "See the [quick start](docs/QUICK_START.md) for requirements and controls.\n",
        encoding="utf-8",
    )


def pack(stage_folder, archive, revision):
    if not list(stage_folder.glob("*.prj")) or not (stage_folder / "resources").is_dir():
        raise ValueError("Create the MATLAB Project before packaging")
    files = archive_members(stage_folder)
    manifest = {
        "revision": revision,
        "matlab_release": "R2025b Update 1",
        "files": {file.relative_to(stage_folder).as_posix(): digest(file) for file in files},
    }
    manifest_file = stage_folder / "DELIVERY_MANIFEST.json"
    with manifest_file.open("x", encoding="utf-8") as stream:
        json.dump(manifest, stream, indent=2)
        stream.write("\n")
    archive.parent.mkdir(parents=True, exist_ok=True)
    with zipfile.ZipFile(archive, "x", compression=zipfile.ZIP_DEFLATED, compresslevel=5) as bundle:
        for file in [*files, manifest_file]:
            bundle.write(file, file.relative_to(stage_folder).as_posix())


def extract(archive, output):
    output.mkdir(parents=True, exist_ok=False)
    with zipfile.ZipFile(archive) as bundle:
        manifest = json.loads(bundle.read("DELIVERY_MANIFEST.json"))
        members = bundle.namelist()
        if len(set(members)) != len(members) or set(members) != {"DELIVERY_MANIFEST.json", *manifest["files"]}:
            raise ValueError("Archive contents differ from the delivery manifest")
        for name in members:
            target = output / name
            if target.resolve() == output.resolve() or not target.resolve().is_relative_to(output.resolve()):
                raise ValueError(f"Invalid delivery member path: {name}")
            target.parent.mkdir(parents=True, exist_ok=True)
            with bundle.open(name) as source, target.open("xb") as destination:
                shutil.copyfileobj(source, destination)
            if name != "DELIVERY_MANIFEST.json" and digest(target) != manifest["files"][name]:
                raise ValueError(f"SHA-256 mismatch: {name}")


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    commands = parser.add_subparsers(dest="operation", required=True)
    for name, fields in (
        ("stage", ("repo", "artifacts", "output")),
        ("pack", ("stage_folder", "archive", "revision")),
        ("extract", ("archive", "output")),
    ):
        command = commands.add_parser(name)
        for field in fields:
            command.add_argument(field, type=str if field == "revision" else Path)
    args = vars(parser.parse_args())
    operation = args.pop("operation")
    {"stage": stage, "pack": pack, "extract": extract}[operation](**args)


if __name__ == "__main__":
    main()
