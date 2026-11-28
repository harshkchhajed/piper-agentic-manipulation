"""Strict command line + safe-stop helpers shared by the scripts that move the arm (no ROS import: usable offline).

strict_args(): unknown flags, abbreviations, `--flag=value`, repeated flags and missing values all exit non-zero BEFORE any
planning or hardware call (the scripts read values with sys.argv.index, so only the plain `--flag value` form is accepted).
Motion coordinates have no silent fallback: they are required unless --use-lab-defaults is given (the author's lab setup).
"""
import argparse, signal, sys

LAB_DEFAULTS_FLAG = '--use-lab-defaults'


def strict_args(doc, value_flags, bool_flags=(), required=(), stage=None, argv=None):
    argv = sys.argv[1:] if argv is None else list(argv)
    flags = set(value_flags) | set(bool_flags) | {LAB_DEFAULTS_FLAG}
    ap = argparse.ArgumentParser(description=(doc or '').strip().split('\n')[0], allow_abbrev=False)
    if stage:
        ap.add_argument('stage', choices=stage)
    for f in sorted(value_flags):
        ap.add_argument(f, dest=f[2:].replace('-', '_'))
    for f in sorted(set(bool_flags) | {LAB_DEFAULTS_FLAG}):
        ap.add_argument(f, dest=f[2:].replace('-', '_'), action='store_true')
    seen, out, i = set(), [], 0                     # `--flag value` -> `--flag=value` so argparse keeps negative values like -0.06,0.04
    while i < len(argv):
        t = argv[i]
        if t.startswith('--'):
            if '=' in t or t not in flags:
                ap.error(f'unknown or unsupported option {t!r} (use "--flag value"; nothing was sent to the arm)')
            if t in seen:
                ap.error(f'option {t} given twice')
            seen.add(t)
            if t in value_flags:
                if i + 1 >= len(argv):
                    ap.error(f'option {t} needs a value')
                t, i = f'{t}={argv[i + 1]}', i + 1
        out.append(t); i += 1
    args = ap.parse_args(out)
    missing = [f for f in required if f not in seen]
    if missing and LAB_DEFAULTS_FLAG not in seen:
        ap.error(f'motion inputs required: {" ".join(missing)} (or {LAB_DEFAULTS_FLAG} to use the author\'s lab values)')
    return args


def sigterm_as_interrupt():
    """SIGTERM -> KeyboardInterrupt, so the scripts' existing safe-stop (hold the measured pose, motors stay enabled) runs."""
    def _h(signum, frame):
        raise KeyboardInterrupt(f'signal {signum}')
    signal.signal(signal.SIGTERM, _h)
