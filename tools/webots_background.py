#!/usr/bin/env python3
"""
================================================================================
  BACKGROUND WEBOTS LAUNCHER (NO WINDOW, NO TASKBAR ENTRY)
================================================================================
  Webots has no headless mode: --minimize and SW_HIDE still put its windows on
  the user's desktop. This starts it on a separate, never-shown Win32 desktop.

  Python's Popen cannot select a desktop, so popen_background() starts this file
  as a small wrapper process that does. The wrapper passes stdout/stderr and the
  exit code through, and holds Webots in a job object: Webots and its controllers
  die when the wrapper is killed or when the calling script exits for any reason,
  so no invisible instance is left running.

  From Python:
    from webots_background import popen_background
    proc = popen_background([WEBOTS_BIN, *BACKGROUND_FLAGS, world], env=env, ...)

  From a terminal (Ctrl+C stops it):
    python tools/webots_background.py <world.wbt> [extra webots options]
================================================================================
"""

import os
import subprocess
import sys

def find_webots_bin() -> str:
    """Locate webots.exe across R2027a (ucrt64) and R2025a (mingw64) installs."""
    env_bin = os.environ.get("WEBOTS_BIN")
    if env_bin:
        return env_bin
    homes = []
    if os.environ.get("WEBOTS_HOME"):
        homes.append(os.environ["WEBOTS_HOME"])
    homes.append(r"C:\Program Files\Webots")
    candidates = [
        os.path.join(home, "msys64", sub, "bin", "webots.exe")
        for home in homes
        for sub in ("ucrt64", "mingw64")
    ]
    for path in candidates:
        if os.path.isfile(path):
            return path
    return candidates[0]


WEBOTS_BIN = find_webots_bin()
BACKGROUND_FLAGS = ["--mode=fast", "--no-rendering", "--batch", "--minimize", "--stdout", "--stderr"]
DESKTOP_NAME = "folkrace_webots"
LAUNCH_FAILED_RC = 97


def popen_background(cmd, **popen_kwargs) -> subprocess.Popen:
    """subprocess.Popen for a Webots command line, with every window kept off the user's desktop.

    Adds --minimize when missing: without it Webots crashes on the hidden desktop (0xC0000005).
    Redirect stdout and stderr, otherwise the output of Webots is lost.
    """
    if sys.platform != "win32":
        return subprocess.Popen(cmd, **popen_kwargs)
    if "--minimize" not in cmd:
        cmd = [cmd[0], "--minimize", *cmd[1:]]
    wrapper = [sys.executable, "-I", os.path.abspath(__file__), "--wrap", str(os.getpid()), *cmd]
    popen_kwargs["creationflags"] = popen_kwargs.get("creationflags", 0) | subprocess.CREATE_NO_WINDOW
    return subprocess.Popen(wrapper, **popen_kwargs)


def _run_on_hidden_desktop(parent_pid: int, cmd) -> int:
    """Wrapper process body: run cmd on the hidden desktop until it or the parent exits."""
    import ctypes as C
    from ctypes import wintypes as W

    user32 = C.WinDLL("user32", use_last_error=True)
    k32 = C.WinDLL("kernel32", use_last_error=True)

    class StartupInfo(C.Structure):
        _fields_ = [
            ("cb", W.DWORD), ("lpReserved", W.LPWSTR), ("lpDesktop", W.LPWSTR), ("lpTitle", W.LPWSTR),
            ("dwX", W.DWORD), ("dwY", W.DWORD), ("dwXSize", W.DWORD), ("dwYSize", W.DWORD),
            ("dwXCountChars", W.DWORD), ("dwYCountChars", W.DWORD), ("dwFillAttribute", W.DWORD),
            ("dwFlags", W.DWORD), ("wShowWindow", W.WORD), ("cbReserved2", W.WORD), ("lpReserved2", C.c_void_p),
            ("hStdInput", W.HANDLE), ("hStdOutput", W.HANDLE), ("hStdError", W.HANDLE),
        ]

    class ProcessInfo(C.Structure):
        _fields_ = [("hProcess", W.HANDLE), ("hThread", W.HANDLE), ("pid", W.DWORD), ("tid", W.DWORD)]

    class JobLimits(C.Structure):  # JOBOBJECT_EXTENDED_LIMIT_INFORMATION
        _fields_ = [
            ("PerProcessUserTimeLimit", C.c_int64), ("PerJobUserTimeLimit", C.c_int64), ("LimitFlags", W.DWORD),
            ("MinimumWorkingSetSize", C.c_size_t), ("MaximumWorkingSetSize", C.c_size_t),
            ("ActiveProcessLimit", W.DWORD), ("Affinity", C.c_size_t),
            ("PriorityClass", W.DWORD), ("SchedulingClass", W.DWORD),
            ("IoInfo", C.c_uint64 * 6),
            ("ProcessMemoryLimit", C.c_size_t), ("JobMemoryLimit", C.c_size_t),
            ("PeakProcessMemoryUsed", C.c_size_t), ("PeakJobMemoryUsed", C.c_size_t),
        ]

    def declare(fn, restype, *argtypes):
        fn.restype, fn.argtypes = restype, argtypes
        return fn

    create_desktop = declare(user32.CreateDesktopW, W.HANDLE, W.LPCWSTR, W.LPCWSTR, C.c_void_p, W.DWORD, W.DWORD, C.c_void_p)
    create_process = declare(
        k32.CreateProcessW, W.BOOL, W.LPCWSTR, W.LPWSTR, C.c_void_p, C.c_void_p, W.BOOL, W.DWORD,
        C.c_void_p, W.LPCWSTR, C.POINTER(StartupInfo), C.POINTER(ProcessInfo))
    open_process = declare(k32.OpenProcess, W.HANDLE, W.DWORD, W.BOOL, W.DWORD)
    create_job = declare(k32.CreateJobObjectW, W.HANDLE, C.c_void_p, W.LPCWSTR)
    set_job_info = declare(k32.SetInformationJobObject, W.BOOL, W.HANDLE, C.c_int, C.c_void_p, W.DWORD)
    assign_job = declare(k32.AssignProcessToJobObject, W.BOOL, W.HANDLE, W.HANDLE)
    resume_thread = declare(k32.ResumeThread, W.DWORD, W.HANDLE)
    terminate = declare(k32.TerminateProcess, W.BOOL, W.HANDLE, W.UINT)
    wait_multiple = declare(k32.WaitForMultipleObjects, W.DWORD, W.DWORD, C.POINTER(W.HANDLE), W.BOOL, W.DWORD)
    get_exit_code = declare(k32.GetExitCodeProcess, W.BOOL, W.HANDLE, C.POINTER(W.DWORD))
    get_std_handle = declare(k32.GetStdHandle, W.HANDLE, W.DWORD)

    def check(result, what):
        if not result:
            err = C.get_last_error()
            print(f"[webots_background] {what} failed: {C.FormatError(err)} ({err})", file=sys.stderr, flush=True)
            sys.exit(LAUNCH_FAILED_RC)
        return result

    SYNCHRONIZE, GENERIC_ALL = 0x00100000, 0x10000000
    CREATE_SUSPENDED, CREATE_NO_WINDOW = 0x4, 0x08000000
    STARTF_USESTDHANDLES = 0x100
    JOB_EXTENDED_LIMITS, KILL_ON_JOB_CLOSE = 9, 0x2000
    INFINITE = 0xFFFFFFFF

    parent = check(open_process(SYNCHRONIZE, False, parent_pid), "Opening the calling process")
    # Opens the existing desktop when parallel workers already created it. The handle
    # stays open for the life of this process, which keeps the desktop alive.
    check(create_desktop(DESKTOP_NAME, None, None, 0, GENERIC_ALL, None), "Creating the hidden desktop")

    # Never closed explicitly: the job handle closes with this process and takes Webots with it.
    job = check(create_job(None, None), "Creating the job object")
    limits = JobLimits(LimitFlags=KILL_ON_JOB_CLOSE)
    check(set_job_info(job, JOB_EXTENDED_LIMITS, C.byref(limits), C.sizeof(limits)), "Configuring the job object")

    si = StartupInfo(cb=C.sizeof(StartupInfo), lpDesktop=f"WinSta0\\{DESKTOP_NAME}", dwFlags=STARTF_USESTDHANDLES)
    si.hStdInput, si.hStdOutput, si.hStdError = (get_std_handle(n & 0xFFFFFFFF) for n in (-10, -11, -12))
    pi = ProcessInfo()
    cmdline = C.create_unicode_buffer(subprocess.list2cmdline(cmd))
    check(create_process(None, cmdline, None, None, True, CREATE_SUSPENDED | CREATE_NO_WINDOW,
                         None, None, C.byref(si), C.byref(pi)), f"Starting {cmd[0]}")
    if not assign_job(job, pi.hProcess):
        err = C.get_last_error()
        terminate(pi.hProcess, LAUNCH_FAILED_RC)
        C.set_last_error(err)
        check(False, "Assigning Webots to the job object")
    resume_thread(pi.hThread)

    if wait_multiple(2, (W.HANDLE * 2)(pi.hProcess, parent), False, INFINITE) != 0:
        return LAUNCH_FAILED_RC  # Caller is gone; exiting closes the job and stops Webots.
    code = W.DWORD()
    get_exit_code(pi.hProcess, C.byref(code))
    return code.value


def main() -> int:
    args = sys.argv[1:]
    if len(args) >= 3 and args[0] == "--wrap":
        return _run_on_hidden_desktop(int(args[1]), args[2:])
    if not args or args[0] in ("-h", "--help"):
        print(__doc__)
        return 0
    world = os.path.abspath(args[0])
    if not os.path.isfile(world):
        print(f"[webots_background] World not found: {world}", file=sys.stderr)
        return 2
    proc = popen_background([WEBOTS_BIN, *BACKGROUND_FLAGS, *args[1:], world], stdout=sys.stdout, stderr=sys.stderr)
    try:
        return proc.wait()
    except KeyboardInterrupt:
        proc.kill()
        return 130


if __name__ == "__main__":
    # Windows exit codes such as 0xC0000005 exceed what sys.exit accepts as a signed int.
    rc = main()
    sys.exit(rc - 0x100000000 if rc > 0x7FFFFFFF else rc)
