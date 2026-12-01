"""Prepare a pinned Gate B snapshot and run MATLAB in a guarded Windows job."""

import argparse
from datetime import datetime, timezone
import json
import math
import os
from pathlib import Path
import shutil
import subprocess
import sys
import time

import gate_a


MIB = 1024**2
SUITES = (
    "smoke", "initialization", "driveline", "full-smoke", "full", "full-spring-causality",
    "course-controller", "lite-platform", "lite-replay", "lite-baseline", "lite-detailed", "lite-comparison",
    "b1-startup", "full-wrench-bookkeeping", "full-tire-contact",
    "full-contact-body-balance", "b2-startup", "b2-ports", "b2-native-assembly",
    "b2-geometry", "b2-full-compile", "b2-preflight", "full-event",
)
FULL_MODEL_SUITES = {
    "full-smoke", "full", "full-spring-causality", "b2-full-compile", "b2-preflight", "full-event",
    # Native object compilation and diagram updates can allocate substantial
    # Simscape/Multibody state even for a single corner. Protect these in
    # the same way as Full: job limit PLUS host reserve before launching.
    "b2-native-assembly", "b2-geometry",
}
FULL_MODEL_START_BYTES = 6144 * MIB
GEOMETRY_SUITES = {"b2-native-assembly", "b2-geometry"}
DRIVELINE_STARTS = ("rest", "stock", "locked-rotor", "unlocked-left-sun",
                    "locked-seeded", "zero-chain-drag", "open-reference",
                    "production-rest", "production-seeded")
GEOMETRY_SCOPES = ("chassis", "front-left", "rear-left", "front-pair", "rear-pair", "four")
MARKER = "gate-b-matlab-status.txt"
ENTRY_FILE = "gate_b_entry.m"
PROGRESS = "progress.json"
REQUEST = "request.json"
ENTRY = """gateRoot = fileparts(mfilename('fullpath'));
cd(gateRoot);
marker = fullfile(gateRoot,'results','gate-b-matlab-status.txt');
writelines(["STARTED";string(version)],marker);
try
    assert(strcmp(version('-release'),'2025b'),'Gate B requires R2025b.');
    suite = "__SUITE__";
    if suite == "full-event"
        request=jsondecode(fileread(fullfile(gateRoot,'full-event-input.json')));
        route=""; timing="";
        if request.custom
            route=fullfile(gateRoot,'full-event-route.csv');
            timing=fullfile(gateRoot,'full-event-timing.json');
        end
        fs_event_run(string(request.event),fullfile(gateRoot,'results','native-coupling','full-event'), ...
            Profile="Detailed",Backend="Full",Parameters=request.parameters,CourseFile=timing,RouteFile=route);
    elseif suite == "b2-startup"
        writelines(["Version: "+string(version); "MATLAB root: "+string(matlabroot); ...
            "Preferences: "+string(prefdir); "Temporary directory: "+string(tempdir)], ...
            fullfile(gateRoot,'results','startup-paths.txt'));
    elseif startsWith(suite,"lite-")
        folder=fullfile(gateRoot,'results','native-coupling',suite);
        mkdir(folder);
        addpath(fullfile(gateRoot,'tools'));
        if suite=="lite-platform"
            verify_lite_platform(folder);
        elseif suite=="lite-replay"
            verify_lite_replay(folder);
        else
            profiles=["Baseline","Detailed","Comparison"];
            profile=profiles(lower(profiles)==extractAfter(suite,"lite-"));
            fs_lite_project(profile,struct('OutputDir',folder,'SaveTraces',true));
        end
    else
        fs_environment();
        if exist('library.settingsLookup','file') || ~isempty(which('library.settingsLookup'))
            settings=library.settingsLookup();
            assert(settings.gatePass,'Simscape library policy check did not pass.');
        end
        if startsWith(suite,"b2-") || suite=="b1-startup" || suite=="course-controller" || suite=="full-wrench-bookkeeping" || suite=="full-tire-contact" || suite=="full-contact-body-balance"
            folder=fullfile(gateRoot,'results','native-coupling',suite);
            mkdir(folder);
            addpath(fullfile(gateRoot,'tools'));
            if suite=="b2-ports" || suite=="b2-preflight"
                verify_gate_b2_ports(false,fullfile(folder,'port-unit.log'));
                verify_gate_b2_ports(true,fullfile(folder,'port-subsystem.log'));
            end
            if suite=="course-controller"
                verify_course_command(folder);
            elseif suite=="full-wrench-bookkeeping"
                verify_full_wrench_bookkeeping(folder);
            elseif suite=="full-tire-contact"
                verify_full_tire_contact(folder);
            elseif suite=="full-contact-body-balance"
                verify_full_contact_body_balance(folder);
            elseif suite=="b1-startup"
                verify_gate_b1_start(folder,"__DRIVELINE_START__");
            elseif suite=="b2-geometry"
                verify_gate_b2_geometry(folder,"__GEOMETRY_SCOPE__");
            elseif suite=="b2-native-assembly"
                verify_gate_b2_geometry(folder,"__GEOMETRY_SCOPE__",true);
            elseif suite=="b2-full-compile" || suite=="b2-preflight"
                verify_gate_b2_build(folder);
            end
        else
            fs_gate_b(suite);
        end
    end
    writelines(["PASS";string(version);"__SUITE__"],marker);
catch err
    writelines(["FAIL";string(version);string(getReport(err,'extended','hyperlinks','off'))],marker);
    rethrow(err);
end
"""
OUTPUTS = [
    f"results/{MARKER}", "results/environment.txt", "results/startup-paths.txt",
    "results/native-coupling/**/*.slx", "results/native-coupling/**/*.csv",
    "results/native-coupling/**/*.mat", "results/native-coupling/**/*.log",
    "results/native-coupling/**/*.txt", "results/native-coupling/**/*.png",
    "results/native-coupling/**/*.json",
]
REASONS = {
    "BUSY": "Another Gate B supervisor holds the Windows mutex.",
    "HOST_MEMORY_LOW": "Available physical memory fell below the configured host reserve.",
    "MEMORY_LIMIT": "Peak process-tree memory reached the watchdog threshold.",
    "TIMEOUT": "Gate B reached the wall-clock timeout.",
}
EXIT_CODES = {
    "PASS": 0, "FAIL": 1, "BLOCKED": 2, "TIMEOUT": 3, "MEMORY_LIMIT": 3,
    "HOST_MEMORY_LOW": 3, "BUSY": 4, "INTERRUPTED": 5,
}
ACTIVE = {"QUEUED", "STARTING", "RUNNING", "COLLECTING"}


def utc():
    return datetime.now(timezone.utc).isoformat()


def write_json(path, data):
    temporary = path.with_suffix(".tmp")
    temporary.write_text(json.dumps(data, indent=2) + "\n", encoding="utf-8")
    for attempt in range(5):
        try:
            temporary.replace(path)
            return
        except PermissionError:
            if attempt == 4:
                raise
            time.sleep(0.05)


def read_json(path):
    # Windows can briefly deny a read while the supervisor replaces the file.
    for attempt in range(5):
        try:
            return json.loads(path.read_text(encoding="utf-8"))
        except PermissionError:
            if attempt == 4:
                raise
            time.sleep(0.05)


def report_progress(case, progress, status, **fields):
    progress.update(fields, status=status, updated_utc=utc())
    write_json(case / PROGRESS, progress)


def matlab_command(executable, snapshot, *, explicit_startup=False):
    matlab = shutil.which(executable)
    if matlab is None:
        return None
    entry = (snapshot / ENTRY_FILE).as_posix().replace("'", "''")
    startup = ["-sd", str(snapshot)] if explicit_startup else []
    return [matlab, "-wait", *startup, "-batch", f"run('{entry}')"]


def create_entry(suite, geometry_scope, driveline_start):
    return (ENTRY.replace("__SUITE__", suite).replace("__GEOMETRY_SCOPE__", geometry_scope)
            .replace("__DRIVELINE_START__", driveline_start))


def minimum_start_memory(suite, memory, reserve):
    if suite in FULL_MODEL_SUITES:
        return max(FULL_MODEL_START_BYTES, reserve + memory)
    return reserve


def supervise(case):
    import gate_b_windows

    request = read_json(case / REQUEST)
    evidence = read_json(case / "evidence.json")
    snapshot = case / "checkout"
    reserve = request["reserve_bytes"]
    memory = request["memory_bytes"]
    admission = minimum_start_memory(evidence["suite"], memory, reserve)
    progress = dict(
        suite=evidence["suite"], revision=evidence["revision"],
        supervisor_pid=os.getpid(), supervisor_identity=gate_b_windows.process_identity(os.getpid()),
        timeout_seconds=request["timeout_seconds"], memory_limit_bytes=memory,
        host_reserve_bytes=reserve, minimum_start_bytes=admission,
    )

    def report(status, **fields):
        report_progress(case, progress, status, **fields)
        if "elapsed_seconds" in fields:
            sample = {"utc": progress["updated_utc"], **fields}
            with (case / "resource-samples.jsonl").open("a", encoding="utf-8") as stream:
                stream.write(json.dumps(sample) + "\n")

    report("STARTING")
    detail = None
    try:
        command = request["command"]
        if command is None:
            raise FileNotFoundError("MATLAB executable could not be resolved.")
        preference_directory = request.get("preference_directory")
        if preference_directory:
            os.environ["MATLAB_PREFDIR"] = preference_directory
            temp_directory = str(case / "matlab-temp")
            Path(temp_directory).mkdir(exist_ok=True)
            os.environ.update(TEMP=temp_directory, TMP=temp_directory)
        outcome, returncode = gate_b_windows.run(
            command, snapshot, case, request["timeout_seconds"], memory, reserve, report,
            minimum_start_bytes=admission,
        )
    except (OSError, KeyboardInterrupt) as error:
        outcome, returncode = ("INTERRUPTED" if isinstance(error, KeyboardInterrupt) else "BLOCKED"), None
        detail = str(error) or "Validation supervisor interrupted."

    report("COLLECTING")
    gate_a.collect(evidence, snapshot, returncode, marker_name=MARKER, output_patterns=OUTPUTS)
    if outcome != "EXITED":
        if outcome == "HOST_MEMORY_LOW" and not progress.get("matlab_pid"):
            detail = (f"MATLAB did not start. Available memory: {progress['host_available_bytes'] // MIB} MiB, "
                      f"required at launch: {admission // MIB} MiB.")
        evidence["status"] = outcome
        evidence["reason"] = detail or REASONS[outcome]
    if progress.get("tree_exit_confirmed") is False:
        evidence["tree_exit_confirmed"] = False
    evidence["launcher_sha256"] = gate_a.hashes(case, ["launcher.log", "stderr.log", "resource-samples.jsonl"])
    evidence["watchdog"] = {key: value for key, value in progress.items() if key != "status"}
    write_json(case / "evidence.json", evidence)
    report(evidence["status"], exit_code=returncode, reason=evidence.get("reason"))
    print(f"{evidence['status']}: Gate B {evidence['suite']}.", flush=True)
    return EXIT_CODES[evidence["status"]]


def show_status(case):
    file = case / PROGRESS
    if not file.is_file():
        print(json.dumps(read_json(case / "evidence.json"), indent=2))
        return 0
    progress = read_json(file)
    if progress["status"] in ACTIVE:
        pid = progress.get("supervisor_pid")
        token = progress.get("supervisor_identity")
        if pid and token and os.name == "nt":
            import gate_b_windows
            if gate_b_windows.process_identity(pid) != token:
                progress["last_recorded_status"] = progress["status"]
                progress["status"] = "INTERRUPTED"
        elif progress["status"] == "QUEUED":
            age = datetime.now(timezone.utc) - datetime.fromisoformat(progress["updated_utc"])
            if age.total_seconds() > 30:
                progress["last_recorded_status"] = "QUEUED"
                progress["status"] = "INTERRUPTED"
    marker = case / "checkout" / "results" / MARKER
    if marker.exists():
        progress["matlab_marker"] = marker.read_text(encoding="utf-8-sig", errors="replace").splitlines()[:2]
    print(json.dumps(progress, indent=2))
    return 0


def start_detached(case):
    with (case / "supervisor.log").open("wb") as log:
        worker = subprocess.Popen(
            [sys.executable, "-B", str(Path(__file__).resolve()), "--worker", str(case)],
            cwd=case, stdin=subprocess.DEVNULL, stdout=log, stderr=subprocess.STDOUT,
            creationflags=subprocess.DETACHED_PROCESS | subprocess.CREATE_NEW_PROCESS_GROUP,
        )
    return worker.pid


def bounded_int(minimum, maximum=None):
    def parse(value):
        try:
            result = int(value)
        except ValueError as error:
            raise argparse.ArgumentTypeError("Expected an integer.") from error
        if result < minimum:
            raise argparse.ArgumentTypeError(f"Expected an integer of at least {minimum}.")
        if maximum is not None and result > maximum:
            raise argparse.ArgumentTypeError(f"Expected an integer of at most {maximum}.")
        return result
    return parse


def read_event_request(file):
    request = json.loads(file.read_text(encoding="utf-8-sig"))
    event = request["event"]
    parameters = request.get("parameters", {})
    paths = (request.get("timing", ""), request.get("route", ""))
    if event not in ("acceleration", "skidpad", "autocross", "endurance"):
        raise ValueError("Unknown competition event")
    if not isinstance(parameters, dict) or not set(parameters) <= {"springF", "springR", "chainRatio", "gearRatio"}:
        raise ValueError("Full supports spring rates and the two reduction ratios")
    if not all(type(value) in (int, float) and math.isfinite(value) and value > 0 for value in parameters.values()):
        raise ValueError("Full design overrides must be positive and finite")
    if bool(paths[0]) != bool(paths[1]) or (paths[0] and event == "acceleration"):
        raise ValueError("Select both timing and route for an external course")
    files = [(file.parent / Path(path)).resolve(strict=True) for path in paths if path]
    if any(not path.is_file() for path in files):
        raise ValueError("Course inputs must be files")
    return {"event": event, "parameters": parameters, "custom": bool(files)}, files


def copy_event_request(snapshot, request, files):
    write_json(snapshot / "full-event-input.json", request)
    for source, name in zip(files, ("full-event-timing.json", "full-event-route.csv")):
        shutil.copyfile(source, snapshot / name)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--ref", default="HEAD", help="Immutable source revision to run")
    parser.add_argument("--suite", choices=SUITES, default="smoke")
    parser.add_argument("--matlab", default="matlab")
    parser.add_argument("--event-request", type=Path, help="JSON input for the guarded full-event suite")
    parser.add_argument("--driveline-start", choices=DRIVELINE_STARTS, default=None)
    parser.add_argument("--geometry-scope", choices=GEOMETRY_SCOPES, default=None)
    parser.add_argument("--isolated-prefs", action="store_true", help="Use fresh preferences and temp paths")
    parser.add_argument("--timeout-sec", type=bounded_int(1, 900), default=900)
    parser.add_argument("--memory-mib", type=bounded_int(64, 4096), default=4096)
    parser.add_argument("--reserve-mib", type=bounded_int(2048), default=2048)
    mode = parser.add_mutually_exclusive_group()
    mode.add_argument("--prepare-only", action="store_true")
    mode.add_argument("--detach", action="store_true", help="Start a Windows supervisor and return")
    mode.add_argument("--status", type=Path, metavar="CASE", help="Read saved status without starting MATLAB")
    mode.add_argument("--worker", type=Path, help=argparse.SUPPRESS)
    args = parser.parse_args()
    if args.status:
        return show_status(args.status.resolve())
    if os.name != "nt" and not args.prepare_only:
        parser.error("Guarded Gate B execution requires Windows.")
    if args.worker:
        return supervise(args.worker.resolve())

    is_delivery = (gate_a.ROOT / "DELIVERY_MANIFEST.json").is_file()
    if is_delivery and args.ref != "HEAD":
        parser.error("The delivery package has one immutable revision")
    if bool(args.event_request) != (args.suite == "full-event"):
        parser.error("--event-request is required for, and specific to, full-event")
    if args.event_request:
        try:
            request, files = read_event_request(args.event_request.resolve())
        except (KeyError, OSError, TypeError, ValueError) as error:
            parser.error(f"Invalid full-event request: {error}")

    if args.driveline_start and args.suite != "b1-startup":
        parser.error("--driveline-start requires --suite b1-startup")
    if args.geometry_scope and args.suite not in GEOMETRY_SUITES:
        parser.error("--geometry-scope requires b2-native-assembly or b2-geometry")
    if args.isolated_prefs and args.suite not in ("b2-startup", "full-event"):
        parser.error("--isolated-prefs requires b2-startup or full-event")
    geometry_scope = args.geometry_scope or "front-left"
    driveline_start = args.driveline_start or "rest"
    memory_bytes = args.memory_mib * MIB
    reserve_bytes = args.reserve_mib * MIB
    required = minimum_start_memory(args.suite, memory_bytes, reserve_bytes)
    available = None
    if not args.prepare_only:
        import gate_b_windows
        available = gate_b_windows.available_memory()
    blocked = available is not None and available < required
    entry = create_entry(args.suite, geometry_scope, driveline_start)
    if blocked and is_delivery:
        case, evidence, _ = gate_a.delivery_case("gate-b")
    elif blocked:
        case, evidence = gate_a.new_case(args.ref, "gate-b")
    elif is_delivery:
        case, snapshot, evidence = gate_a.prepare_delivery("gate-b", ENTRY_FILE, entry)
    else:
        case, snapshot, evidence = gate_a.prepare(
            args.ref, gate="gate-b", entry_file=ENTRY_FILE,
            entry=entry,
        )
    if not blocked and args.event_request:
        copy_event_request(snapshot, request, files)
    evidence["suite"] = args.suite
    if args.suite == "b1-startup":
        evidence["driveline_start"] = driveline_start
    if args.suite in GEOMETRY_SUITES:
        evidence["geometry_scope"] = geometry_scope
    if args.suite in ("b2-startup", "full-event"):
        evidence["isolated_prefs"] = args.isolated_prefs
    if blocked:
        note = (f"Available memory: {available // MIB} MiB. "
                f"Required at launch: {required // MIB} MiB.")
        evidence.update(status="HOST_MEMORY_LOW", reason=note, stage="before_snapshot",
                        host_available_bytes=available, minimum_start_bytes=required,
                        host_reserve_bytes=reserve_bytes, memory_limit_bytes=memory_bytes,
                        timeout_seconds=args.timeout_sec, matlab_launched=False)
        gate_a.save_evidence(case, evidence)
        print(f"Evidence folder: {case}", flush=True)
        print(f"HOST_MEMORY_LOW: {note}", flush=True)
        return EXIT_CODES["HOST_MEMORY_LOW"]
    gate_a.save_evidence(case, evidence)
    print(f"Evidence folder: {case}", flush=True)
    print(f"MATLAB entry point: {snapshot / ENTRY_FILE}", flush=True)
    if args.prepare_only:
        return 0
    preference_directory = None
    if args.isolated_prefs:
        preference_directory = case / "matlab-prefs"
        preference_directory.mkdir()
    write_json(case / REQUEST, {
        "preference_directory": str(preference_directory) if preference_directory else None,
        "command": matlab_command(args.matlab, snapshot, explicit_startup=args.isolated_prefs),
        "timeout_seconds": args.timeout_sec,
        "memory_bytes": memory_bytes,
        "reserve_bytes": reserve_bytes,
    })
    if not args.detach:
        return supervise(case)

    report_progress(case, {"suite": args.suite, "revision": evidence["revision"]}, "QUEUED")
    try:
        worker_pid = start_detached(case)
    except OSError as error:
        evidence.update(status="BLOCKED", reason=str(error))
        write_json(case / "evidence.json", evidence)
        report_progress(case, {"suite": args.suite}, "BLOCKED", reason=str(error))
        return EXIT_CODES["BLOCKED"]
    print(f"Supervisor PID: {worker_pid}", flush=True)
    return 0


if __name__ == "__main__":
    sys.exit(main())
