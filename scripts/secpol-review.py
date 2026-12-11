#!/usr/bin/env python3
"""Review the security policy that secpolgenerate recorded for mjrt.

    scripts/secpol-review.py policy.txt

policy.txt is /dev/secpolgenerate/policy, fetched from an image built with
mkqnximage --secpol=open after running "mjrt-start.sh secpol" and
"scripts/demo.sh --learn" there (docs/SECURITY.md). QNX advises against applying a
recorded policy blindly, so this prints every rule that mentions mjrt's types for a
person to read, and checks that the controllers' lockdown will hold:

  * mjrt_t, ctl_t and mjweb_t are declared (the recording saw all three);
  * a derive_type rule maps ctl_t and "run" to a run type (controllers/ctl_common.c
    switches to it with secpol_transition_type once it holds its connection to mjrt);
  * the run type has no rules of its own, so it can use the connection it already
    holds and nothing else: no files, no network.

Exit status: 0 if every check passes, 1 if one fails, 2 for usage errors.
Copyright 2026 The mjrt authors. Licensed under the Apache License, Version 2.0.
"""
import re
import sys

OUR_TYPES = ("mjrt_t", "ctl_t", "mjweb_t")
IDENT = re.compile(r"[A-Za-z_][A-Za-z0-9_]*")


def statements(text):
    """Split a policy into statements: comments removed, whitespace collapsed, no ';'."""
    text = re.sub(r"#[^\n]*", "", text)
    for part in text.split(";"):
        stmt = " ".join(part.split())
        if stmt:
            yield stmt


def mentions(stmt, type_name):
    return type_name in IDENT.findall(stmt)


def review(text):
    """Return (ok, report lines) for a policy's text."""
    stmts = list(statements(text))
    declared = set()
    derives = {}
    for s in stmts:
        words = s.split()
        if words[0] == "type":
            declared.update(IDENT.findall(s[len("type"):]))
        elif words[0] == "derive_type" and len(words) == 4:
            derives[(words[1], words[2])] = words[3]

    ok = True
    out = ["mjrt security policy review (%d statements)" % len(stmts), ""]

    missing = [t for t in OUR_TYPES if t not in declared]
    if missing:
        ok = False
        out.append("FAIL types: %s not declared. Start mjrt with 'mjrt-start.sh secpol' while "
                   "secpolgenerate records, so SLM launches every component with its type."
                   % ", ".join(missing))
    else:
        out.append("ok   types: %s declared" % ", ".join(OUR_TYPES))

    run_type = derives.get(("ctl_t", "run"))
    if run_type is None:
        ok = False
        out.append("FAIL lockdown: no 'derive_type ctl_t run ...' rule. Append qnx/mjrt.secpol "
                   "to the policy (it adds ctl_run_t), then run this review again.")
    else:
        out.append("ok   lockdown: controllers switch from ctl_t to %s" % run_type)
        # A rule grants something to its subject, the type after the keyword
        # ("allow ctl_t__run ..."). ctl_t's own rule names the run type as the type it
        # may switch to ("settypeid:ctl_t__run"); that grants the run type nothing.
        run_rules = [s for s in stmts
                     if s.split()[0] not in ("type", "derive_type")
                     and len(s.split()) > 1 and s.split()[1] == run_type]
        if run_rules:
            ok = False
            out.append("FAIL %s has %d rule(s). The controller did these after locking itself "
                       "down; remove them unless you know why they are needed:"
                       % (run_type, len(run_rules)))
            out.extend("       %s;" % s for s in run_rules)
        else:
            out.append("ok   %s has no rules: the connection to mjrt it already holds, nothing else"
                       % run_type)

    for t in OUR_TYPES:
        rules = [s for s in stmts if mentions(s, t) and s.split()[0] != "type"]
        out.append("")
        out.append("rules that mention %s (%d), read them before using this policy:" % (t, len(rules)))
        out.extend("  %s;" % s for s in rules)

    out.append("")
    if ok:
        out.append("result: ok. Build the secure image with "
                   "mkqnximage --secpol=secure --policy=<this file> (docs/SECURITY.md)")
    else:
        out.append("result: FAILED, fix the policy before building a secure image")
    return ok, out


def main(argv):
    if len(argv) != 2 or argv[1] in ("-h", "--help"):
        print(__doc__.split("\n\n")[1].strip(), file=sys.stderr)
        return 2
    if argv[1] == "-":
        text = sys.stdin.read()
    else:
        with open(argv[1], encoding="utf-8", errors="replace") as f:
            text = f.read()
    ok, lines = review(text)
    print("\n".join(lines))
    return 0 if ok else 1


if __name__ == "__main__":
    sys.exit(main(sys.argv))
