#!/usr/bin/env python3
"""Regenerate the API map in docs/QNX_EVIDENCE.md from the C sources.

    python scripts/qnx-evidence.py          rewrite the generated section
    python scripts/qnx-evidence.py --check  exit 1 if it is out of date (CI)

Every QNX and real-time API that mjrt, the controllers and mjweb call is listed
with the file, function and line where it is called, so the map can't drift
from the code.
Copyright 2026 The mjrt authors. Licensed under the Apache License, Version 2.0.
"""
import pathlib
import re
import sys

ROOT = pathlib.Path(__file__).resolve().parents[1]
DOC = ROOT / "docs" / "QNX_EVIDENCE.md"
SOURCES = sorted([*(ROOT / "mjrt").glob("*.c"), *(ROOT / "controllers").glob("*.c"),
                  *(ROOT / "mjweb").glob("*.c")])
BEGIN = "<!-- BEGIN GENERATED: scripts/qnx-evidence.py -->"
END = "<!-- END GENERATED -->"

APIS = [
    ("Message passing", ["ChannelCreate", "ConnectAttach", "MsgReceivePulse", "MsgSend",
                         "MsgReply", "MsgError", "_RESMGR_NOREPLY"]),
    ("Timers and pulses", ["timer_create", "timer_settime", "SIGEV_PULSE_INIT"]),
    ("Scheduling, CPU and memory", ["pthread_attr_setschedpolicy", "pthread_setschedparam",
                                    "ThreadCtl", "pthread_mutexattr_setprotocol", "mlockall"]),
    ("Time", ["ClockCycles", "SYSPAGE_ENTRY"]),
    ("Resource manager", ["dispatch_create_channel", "secpol_resmgr_attach", "resmgr_attach",
                          "iofunc_func_init", "iofunc_attr_init", "iofunc_open", "iofunc_ocb_attach",
                          "iofunc_ocb_detach", "iofunc_read_verify", "iofunc_write_verify",
                          "iofunc_unblock_default", "thread_pool_create", "thread_pool_start"]),
    ("Security policies", ["secpol_transition_type"]),
    ("System logger", ["slog2_register", "slog2f"]),
    ("Tracelogger", ["trace_logi", "trace_logf"]),
    ("Supervision", ["kill"]),
]

FUNC_DEF = re.compile(r"^(?:static\s+)?(?:inline\s+)?[A-Za-z_][\w\s\*]*?\b([A-Za-z_]\w*)\s*\([^;]*$")


def code_lines(path):
    """Yield (line number, code without comments) for a C file."""
    in_comment = False
    for no, line in enumerate(path.read_text(encoding="utf-8").splitlines(), 1):
        out = ""
        i = 0
        while i < len(line):
            if in_comment:
                j = line.find("*/", i)
                if j < 0:
                    i = len(line)
                else:
                    in_comment, i = False, j + 2
            elif line.startswith("/*", i):
                in_comment, i = True, i + 2
            elif line.startswith("//", i):
                break
            elif line[i] == '"':                       # skip string literals
                j = i + 1
                while j < len(line) and line[j] != '"':
                    j += 2 if line[j] == "\\" else 1
                out += '""'
                i = j + 1
            else:
                out += line[i]
                i += 1
        yield no, out


def find_calls():
    found = {}
    for path in SOURCES:
        func = None
        for no, code in code_lines(path):
            m = FUNC_DEF.match(code)
            if m and not code.startswith((" ", "\t", "#")) and m.group(1) not in ("if", "for", "while", "switch"):
                func = m.group(1)
            elif code.startswith("}"):
                func = None
            for _, apis in APIS:
                for api in apis:
                    if re.search(r"(?<![\w.>])" + re.escape(api) + r"\b", code):
                        found.setdefault(api, []).append((path.relative_to(ROOT).as_posix(), func, no))
    return found


def render(found):
    out = [BEGIN, ""]
    for category, apis in APIS:
        rows = [(api, found[api]) for api in apis if api in found]
        if not rows:
            continue
        out += ["### " + category, "", "| API | Called in |", "|---|---|"]
        for api, places in rows:
            by_func = {}
            for file, func, no in places:
                by_func.setdefault((file, func or "(file scope)"), []).append(no)
            cells = ["[`%s`](../%s#L%d) `%s()`" % (file, file, nos[0], func)
                     for (file, func), nos in by_func.items()]
            out.append("| `%s` | %s |" % (api, "<br>".join(cells)))
        out.append("")
    out.append(END)
    return "\n".join(out)


def main(argv):
    doc = DOC.read_text(encoding="utf-8")
    start, end = doc.index(BEGIN), doc.index(END) + len(END)
    new = doc[:start] + render(find_calls()) + doc[end:]
    if "--check" in argv:
        if new != doc:
            print("docs/QNX_EVIDENCE.md is out of date: run python scripts/qnx-evidence.py")
            return 1
        print("docs/QNX_EVIDENCE.md is up to date")
        return 0
    DOC.write_text(new, encoding="utf-8", newline="\n")
    print("updated docs/QNX_EVIDENCE.md")
    return 0


if __name__ == "__main__":
    sys.exit(main(sys.argv))
