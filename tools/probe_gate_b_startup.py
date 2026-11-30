"""Probe Windows directory access without launching MATLAB or creating files."""

import argparse
import ctypes as ct
from ctypes import wintypes as wt
from datetime import datetime, timezone
import json
import os
from pathlib import Path

import gate_b_windows as guard


FILE_ADD_FILE = 0x0002
FILE_SHARE_ALL = 0x0007
OPEN_EXISTING = 3
FILE_FLAG_BACKUP_SEMANTICS = 0x02000000


def inspect(workspace):
    create = guard.api("CreateFileW", wt.HANDLE, wt.LPCWSTR, wt.DWORD, wt.DWORD,
                       ct.c_void_p, wt.DWORD, wt.DWORD, wt.HANDLE)
    close = guard.api("CloseHandle", wt.BOOL, wt.HANDLE)
    locations = {
        "startup_temp": Path(os.environ["TEMP"]),
        "guarded_checkout": workspace,
        "default_preferences": Path(os.environ["APPDATA"]) / "MathWorks/MATLAB/R2025b",
        "local_mathworks_cache": Path(os.environ["LOCALAPPDATA"]) / "MathWorks",
        "service_host": Path(os.environ["LOCALAPPDATA"]) / "MathWorks/ServiceHost",
    }
    checks = {}
    for name, path in locations.items():
        directory = create(str(path), FILE_ADD_FILE, FILE_SHARE_ALL, None, OPEN_EXISTING,
                           FILE_FLAG_BACKUP_SEMANTICS, None)
        code = ct.get_last_error() if directory == wt.HANDLE(-1).value else 0
        if code == 0:
            guard.checked(close(directory))
        checks[name] = {"file_add_file_granted": code == 0, "win32_error": code}
    return {"status": "DIRECTORY_ACCESS_ONLY", "sampled_utc": datetime.now(timezone.utc).isoformat(),
            "available_physical_bytes": guard.available_memory(), "matlab_started": False,
            "checks": checks}


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--checkout", type=Path, default=Path.cwd())
    args = parser.parse_args()
    print(json.dumps(inspect(args.checkout.resolve()), indent=2))


if __name__ == "__main__":
    main()
