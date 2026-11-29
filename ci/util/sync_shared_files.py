#!/usr/bin/env python3
#
# Verifies that every copy of a shared source file is byte-for-byte identical
# to its canonical copy, and that every canonical file carries the standard
# "shared file" banner (SHARED_BANNER below) just under its license comment, so
# anyone opening a copy is told where to edit. The banner's
# `shared-file-canonical:` line must name the file itself; the check fails if
# it is missing or names anything else. Run with --fix to write missing or
# outdated banners and update the copies instead.
#
# Also checks that .gitattributes marks exactly the copies linguist-generated,
# so GitHub collapses them in PR diffs.
#
# Two kinds of shared source:
#   - the protocol headers, canonical under firmware/src/shared/, copied into
#     the host library and the ESPHome component;
#   - the host library (hostLib/src/), copied into the ESPHome component,
#     because an ESPHome external component only compiles files inside its
#     own directory.

import argparse
import difflib
import shutil
import subprocess
import sys
from pathlib import Path

REPO_ROOT = Path(__file__).resolve().parent.parent.parent

SHARED = REPO_ROOT / 'firmware/src/shared'
HOSTLIB = REPO_ROOT / 'hostLib/src'
ESPHOME = REPO_ROOT / 'esphome/components/fader_buddy'

# Host library files the ESPHome component compiles. Not the Arduino adapter
# (the component has its own) or the umbrella header.
HOSTLIB_FOR_ESPHOME = [
    'fader_buddy_platform.h',
    'fader_buddy_platform.cpp',
    'fader_buddy_protocol.h',
    'fader_buddy_protocol.cpp',
    'fader_buddy_device.h',
    'fader_buddy_device.cpp',
    'fader_buddy_updater.h',
    'fader_buddy_updater.cpp',
    'fader_buddy_host.h',
    'fader_buddy_host.cpp',
]

# canonical -> copies that must match it exactly
SHARED_FILES = {
    SHARED / 'i2c_data.h': [
        ESPHOME / 'i2c_data.h',
        HOSTLIB / 'i2c_data.h',
    ],
    SHARED / 'bootloader_protocol.h': [
        ESPHOME / 'bootloader_protocol.h',
        HOSTLIB / 'bootloader_protocol.h',
    ],
}
for name in HOSTLIB_FOR_ESPHOME:
    SHARED_FILES[HOSTLIB / name] = [ESPHOME / name]

SCRIPT = Path(__file__).resolve().relative_to(REPO_ROOT)

# Goes directly below the license comment of every canonical file. It names
# only the canonical path, so it reads the same in the canonical file and in
# every copy, and the copies stay byte-for-byte identical.
SHARED_BANNER = """/*
 * SHARED FILE: edit only the canonical copy named below, then run
 * `python3 {script} --fix`, which copies it over every other copy.
 * CI fails if a copy drifts, or if the path below names the wrong file.
 * shared-file-canonical: {canonical}
 */
"""


def banner_for(canonical):
    return SHARED_BANNER.format(canonical=canonical.relative_to(REPO_ROOT), script=SCRIPT)


def with_banner(text, banner):
    """text with banner placed after its leading license comment, or None if
    the file doesn't start with one."""
    if not text.startswith('/*'):
        return None
    end = text.index('*/') + len('*/\n')
    head, rest = text[:end], text[end:]
    if rest.startswith('\n' + banner):
        return text
    if rest.startswith('\n/*\n * SHARED FILE'):  # an outdated banner: replace it
        rest = rest[rest.index('*/') + len('*/\n'):]
    return head + '\n' + banner + rest


def check_gitattributes():
    """Every copy, and nothing else, must be marked linguist-generated. Asks
    git for the resolved attribute rather than parsing .gitattributes, so any
    pattern that marks the right files passes."""
    copies = {copy for copies in SHARED_FILES.values() for copy in copies}
    tracked = subprocess.run(['git', 'ls-files', '-z'], cwd=REPO_ROOT, check=True,
                             capture_output=True).stdout.decode().split('\0')
    paths = sorted({p for p in tracked if p} | {str(c.relative_to(REPO_ROOT)) for c in copies})
    out = subprocess.run(['git', 'check-attr', '--stdin', '-z', 'linguist-generated'], cwd=REPO_ROOT,
                         check=True, capture_output=True, input='\0'.join(paths).encode()).stdout
    fields = out.decode().split('\0')
    status = 0
    for path, _, value in zip(fields[0::3], fields[1::3], fields[2::3]):
        is_copy = REPO_ROOT / path in copies
        marked = value == 'true'
        if is_copy and not marked:
            print(f'error: {path} is a shared-file copy but is not marked linguist-generated in '
                  f'.gitattributes', file=sys.stderr)
            status = 1
        elif marked and not is_copy:
            print(f'error: {path} is marked linguist-generated in .gitattributes but is not a copy '
                  f'made by {Path(__file__).name}', file=sys.stderr)
            status = 1
    return status


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--fix', action='store_true',
                        help='copy each canonical file over its copies instead of checking')
    args = parser.parse_args()

    status = 0
    for canonical, copies in SHARED_FILES.items():
        canonical_text = canonical.read_text()
        expected = with_banner(canonical_text, banner_for(canonical))
        if expected is None:
            print(f'error: {canonical.relative_to(REPO_ROOT)} does not start with a license comment',
                  file=sys.stderr)
            status = 1
        elif expected != canonical_text:
            if args.fix:
                canonical.write_text(expected)
                canonical_text = expected
                print(f'added shared-file banner to {canonical.relative_to(REPO_ROOT)}')
            else:
                print(f'error: {canonical.relative_to(REPO_ROOT)} is missing its shared-file banner, or its '
                      f'banner names the wrong file (run {Path(__file__).name} --fix)', file=sys.stderr)
                status = 1
        for copy in copies:
            copy_text = copy.read_text() if copy.exists() else ''
            if copy_text == canonical_text:
                continue
            if args.fix:
                shutil.copyfile(canonical, copy)
                print(f'updated {copy.relative_to(REPO_ROOT)}')
                continue
            sys.stdout.writelines(difflib.unified_diff(
                canonical_text.splitlines(keepends=True), copy_text.splitlines(keepends=True),
                fromfile=str(canonical.relative_to(REPO_ROOT)), tofile=str(copy.relative_to(REPO_ROOT)),
            ))
            print(f'error: {copy.relative_to(REPO_ROOT)} has drifted from '
                  f'{canonical.relative_to(REPO_ROOT)} (run {Path(__file__).name} --fix)', file=sys.stderr)
            status = 1

    status |= check_gitattributes()
    return status


if __name__ == '__main__':
    sys.exit(main())
