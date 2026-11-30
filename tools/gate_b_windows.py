"""Own one validation process tree with Windows Job Object limits."""

import _winapi
from contextlib import ExitStack, contextmanager
import ctypes as ct
from ctypes import wintypes as wt
import msvcrt
import os
import subprocess
import time


MIB = 1024**2
MUTEX_NAME = r"Local\FS_EV_Model_Gate_B"
SYNCHRONIZE = 0x100000
QUERY_LIMITED_INFORMATION = 0x1000
JOB_ACCOUNTING = 1
JOB_EXTENDED_LIMITS = 9
JOB_MEMORY_LIMIT = 0x200
JOB_KILL_ON_CLOSE = 0x2000
CREATE_SUSPENDED = 0x4
WAIT_ABANDONED = 0x80
WAIT_TIMEOUT = 0x102


class BasicLimits(ct.Structure):
    _fields_ = [
        ("process_time", ct.c_int64), ("job_time", ct.c_int64),
        ("flags", wt.DWORD), ("min_working_set", ct.c_size_t),
        ("max_working_set", ct.c_size_t), ("active_process_limit", wt.DWORD),
        ("affinity", ct.c_size_t), ("priority", wt.DWORD), ("scheduling", wt.DWORD),
    ]


class ExtendedLimits(ct.Structure):
    _fields_ = [
        ("basic", BasicLimits), ("io_counters", ct.c_uint64 * 6),
        ("process_memory", ct.c_size_t), ("job_memory", ct.c_size_t),
        ("peak_process_memory", ct.c_size_t), ("peak_job_memory", ct.c_size_t),
    ]


class Accounting(ct.Structure):
    _fields_ = [
        ("times", ct.c_int64 * 4), ("page_faults", wt.DWORD), ("total", wt.DWORD),
        ("active", wt.DWORD), ("terminated", wt.DWORD),
    ]


class MemoryStatus(ct.Structure):
    _fields_ = [
        ("length", wt.DWORD), ("load", wt.DWORD), ("total_physical", ct.c_uint64),
        ("available_physical", ct.c_uint64), ("other", ct.c_uint64 * 5),
    ]


kernel = ct.WinDLL("kernel32", use_last_error=True)


def api(name, result, *arguments):
    function = getattr(kernel, name)
    function.restype = result
    function.argtypes = arguments
    return function


handle = wt.HANDLE
dword = wt.DWORD
create_mutex = api("CreateMutexW", handle, ct.c_void_p, wt.BOOL, wt.LPCWSTR)
release_mutex = api("ReleaseMutex", wt.BOOL, handle)
create_job = api("CreateJobObjectW", handle, ct.c_void_p, wt.LPCWSTR)
set_job = api("SetInformationJobObject", wt.BOOL, handle, ct.c_int, ct.c_void_p, dword)
query_job = api("QueryInformationJobObject", wt.BOOL, handle, ct.c_int, ct.c_void_p, dword, ct.c_void_p)
assign_job = api("AssignProcessToJobObject", wt.BOOL, handle, handle)
terminate_job = api("TerminateJobObject", wt.BOOL, handle, wt.UINT)
resume_thread = api("ResumeThread", dword, handle)
open_process = api("OpenProcess", handle, dword, wt.BOOL, dword)
file_time = ct.POINTER(wt.FILETIME)
process_times = api("GetProcessTimes", wt.BOOL, handle, file_time, file_time, file_time, file_time)
memory_status = api("GlobalMemoryStatusEx", wt.BOOL, ct.POINTER(MemoryStatus))


def checked(result):
    if not result:
        raise ct.WinError(ct.get_last_error())
    return result


def available_memory():
    data = MemoryStatus()
    data.length = ct.sizeof(data)
    checked(memory_status(ct.byref(data)))
    return int(data.available_physical)


def process_identity(pid):
    proc = open_process(SYNCHRONIZE | QUERY_LIMITED_INFORMATION, False, pid)
    if not proc:
        return None
    try:
        if _winapi.WaitForSingleObject(proc, 0) == _winapi.WAIT_OBJECT_0:
            return None
        created, exited, kernel_time, user = (wt.FILETIME() for _ in range(4))
        checked(process_times(proc, ct.byref(created), ct.byref(exited),
                              ct.byref(kernel_time), ct.byref(user)))
        return (created.dwHighDateTime << 32) | created.dwLowDateTime
    finally:
        _winapi.CloseHandle(proc)


@contextmanager
def single_run():
    mutex = checked(create_mutex(None, False, MUTEX_NAME))
    try:
        result = _winapi.WaitForSingleObject(mutex, 0)
        if result == WAIT_TIMEOUT:
            yield False
            return
        if result not in (_winapi.WAIT_OBJECT_0, WAIT_ABANDONED):
            raise OSError(f"Gate B mutex wait returned {result}")
        try:
            yield True
        finally:
            checked(release_mutex(mutex))
    finally:
        _winapi.CloseHandle(mutex)


def query(job, information_class, structure):
    data = structure()
    checked(query_job(job, information_class, ct.byref(data), ct.sizeof(data), None))
    return data


def start_suspended(command, cwd, output, errors, input_stream):
    streams = (input_stream, output, errors)
    handles = [msvcrt.get_osfhandle(stream.fileno()) for stream in streams]
    startup = subprocess.STARTUPINFO(
        dwFlags=subprocess.STARTF_USESTDHANDLES,
        hStdInput=handles[0], hStdOutput=handles[1], hStdError=handles[2],
        lpAttributeList={"handle_list": handles},
    )
    try:
        for stream_handle in handles:
            os.set_handle_inheritable(stream_handle, True)
        return _winapi.CreateProcess(
            command[0], subprocess.list2cmdline(command), None, None, True,
            CREATE_SUSPENDED | subprocess.CREATE_NO_WINDOW, None, str(cwd), startup,
        )
    finally:
        for stream_handle in handles:
            os.set_handle_inheritable(stream_handle, False)


def stop_job(job):
    if query(job, JOB_ACCOUNTING, Accounting).active:
        checked(terminate_job(job, 1))
        deadline = time.monotonic() + 15
        while query(job, JOB_ACCOUNTING, Accounting).active:
            if time.monotonic() >= deadline:
                return False
            time.sleep(0.1)
    return True


def run(command, cwd, logs, timeout_seconds, memory_bytes, reserve_bytes, report, *, minimum_start_bytes=0):
    """Run a guarded command and report status plus its launcher exit code."""
    with single_run() as acquired:
        if not acquired:
            return "BUSY", None
        available = available_memory()
        report("STARTING", host_available_bytes=available)
        if available < max(reserve_bytes, minimum_start_bytes):
            return "HOST_MEMORY_LOW", None
        with ExitStack() as resources:
            job = checked(create_job(None, None))
            resources.callback(_winapi.CloseHandle, job)
            limits = ExtendedLimits()
            limits.basic.flags = JOB_KILL_ON_CLOSE | JOB_MEMORY_LIMIT
            limits.job_memory = memory_bytes
            checked(set_job(job, JOB_EXTENDED_LIMITS, ct.byref(limits), ct.sizeof(limits)))
            output = resources.enter_context((logs / "launcher.log").open("wb"))
            errors = resources.enter_context((logs / "stderr.log").open("wb"))
            input_stream = resources.enter_context(open(os.devnull, "rb"))
            proc, thread, pid, _ = start_suspended(command, cwd, output, errors, input_stream)
            resources.callback(_winapi.CloseHandle, proc)
            resources.callback(_winapi.CloseHandle, thread)
            if not assign_job(job, proc):
                error = ct.WinError(ct.get_last_error())
                _winapi.TerminateProcess(proc, 1)
                _winapi.WaitForSingleObject(proc, 5000)
                raise error

            started = time.monotonic()
            # Leave headroom so the watchdog usually acts before allocations are denied.
            memory_trigger = memory_bytes - min(256 * MIB, memory_bytes // 8)
            try:
                report("RUNNING", matlab_pid=pid, memory_trigger_bytes=memory_trigger,
                       peak_job_memory_bytes=0, host_available_bytes=available_memory())
                if resume_thread(thread) == 0xFFFFFFFF:
                    raise ct.WinError(ct.get_last_error())
                while True:
                    peak = query(job, JOB_EXTENDED_LIMITS, ExtendedLimits).peak_job_memory
                    available = available_memory()
                    elapsed = time.monotonic() - started
                    report("RUNNING", peak_job_memory_bytes=peak, host_available_bytes=available,
                           elapsed_seconds=round(elapsed, 2))
                    if peak >= memory_trigger:
                        result = "MEMORY_LIMIT", None
                        break
                    if available < reserve_bytes:
                        result = "HOST_MEMORY_LOW", None
                        break
                    if elapsed >= timeout_seconds:
                        result = "TIMEOUT", None
                        break
                    wait_ms = max(0, min(1000, int((timeout_seconds - elapsed) * 1000)))
                    if _winapi.WaitForSingleObject(proc, wait_ms) == _winapi.WAIT_OBJECT_0:
                        peak = query(job, JOB_EXTENDED_LIMITS, ExtendedLimits).peak_job_memory
                        report("RUNNING", peak_job_memory_bytes=peak)
                        result = ("MEMORY_LIMIT", None) if peak >= memory_trigger else (
                            "EXITED", _winapi.GetExitCodeProcess(proc),
                        )
                        break
            finally:
                stopped = stop_job(job)
            report("COLLECTING", tree_exit_confirmed=stopped)
            return result
