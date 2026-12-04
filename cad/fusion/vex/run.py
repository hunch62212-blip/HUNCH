#!/usr/bin/env python3
"""Runner for the cad/fusion/vex build scripts (embeds lib/*.py + vex/vex_lib.py)."""
import glob
import os
import sys

VEX_DIR = os.path.dirname(os.path.abspath(__file__))
CAD_ROOT = os.path.dirname(VEX_DIR)
sys.path.insert(0, os.path.join(CAD_ROOT, 'tools'))
import fusion_mcp as F  # noqa: E402


def vex_prelude():
    parts = [F.prelude()]
    lib_p = os.path.join(VEX_DIR, 'vex_lib.py')
    src = open(lib_p).read()
    parts.append(
        "_m = types.ModuleType('vex_lib'); exec(compile(%r, %r, 'exec'), _m.__dict__); sys.modules['vex_lib'] = _m"
        % (src, lib_p)
    )
    return "\n".join(parts) + "\n"


def run_script(path):
    code = vex_prelude() + open(path).read()
    res = F.call('fusion_mcp_execute', {'featureType': 'script', 'object': {'script': code}})
    out = res.get('result', res)
    for c in out.get('content', []) if isinstance(out, dict) else []:
        if c.get('type') == 'text':
            print(c['text'])
        else:
            print('[', c.get('type'), ']')


def main():
    args = sys.argv[1:]
    if not args:
        print('Usage: run.py <script.py|all> [script2.py ...]')
        return
    if args[0] == 'all':
        scripts = sorted(
            f for f in glob.glob(os.path.join(VEX_DIR, '[0-9][0-9]_*.py'))
        )
    else:
        scripts = [a if os.path.isabs(a) else os.path.join(VEX_DIR, a) for a in args]
    for s in scripts:
        print('>>> Running', os.path.basename(s))
        run_script(s)


if __name__ == '__main__':
    main()
