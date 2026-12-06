#!/usr/bin/env python3
"""Apply the diagnostic-only patch after verifying the exact existing sources."""
import argparse
import hashlib
import json
from pathlib import Path
import subprocess
import sys

parser = argparse.ArgumentParser(description=__doc__)
parser.add_argument('openvins', type=Path)
parser.add_argument('--check-only', action='store_true')
parser.add_argument('--undo', action='store_true')
args = parser.parse_args()
root = args.openvins.resolve()
bundle = Path(__file__).resolve().parent
patch = bundle / 'exposure_diagnostics.patch'
command = ['git', 'apply', '--whitespace=nowarn']
if args.undo:
    command.append('--reverse')
else:
    expected = json.loads((bundle / 'expected_sources.json').read_text())
    mismatches = []
    for name, digest in expected.items():
        target = root / name
        if not target.is_file() or hashlib.sha256(target.read_bytes()).hexdigest() != digest:
            mismatches.append(name)
    if mismatches:
        print('Your sources differ from the version used to prepare this patch. Nothing was changed.', file=sys.stderr)
        print('Please provide your current copies of:', file=sys.stderr)
        print('\n'.join('  '+name for name in mismatches), file=sys.stderr)
        sys.exit(2)
    if (root / 'ov_core/src/track/ExposureDebug.h').exists():
        sys.exit('ExposureDebug.h already exists. Nothing was changed.')
check = subprocess.run(command + ['--check', str(patch)], cwd=str(root))
if check.returncode:
    sys.exit('Patch check failed. Nothing was changed.')
if args.check_only:
    print('Source hashes and patch check passed. No files changed.')
else:
    subprocess.run(command + [str(patch)], cwd=str(root), check=True)
    print('Diagnostics removed.' if args.undo else 'Diagnostics installed. Rebuild ov_core and ov_msckf.')
