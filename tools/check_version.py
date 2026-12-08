#!/usr/bin/env python3
"""Validate src/omni_version.h SemVer fields and optional release tag / CHANGELOG.md entry."""

import argparse
import pathlib
import re
import sys

ROOT = pathlib.Path(__file__).resolve().parent.parent
DEFAULT_HEADER = ROOT / "src" / "omni_version.h"
DEFAULT_CHANGELOG = ROOT / "CHANGELOG.md"

PRERELEASE_RE = re.compile(r"^[0-9A-Za-z-]+(\.[0-9A-Za-z-]+)*$")
LEADING_ZERO_RE = re.compile(r"^0[0-9]+$")


def read_version(header_path: pathlib.Path) -> tuple[str, str]:
    text = header_path.read_text(encoding="utf-8")
    nums: dict[str, int] = {}
    for part in ("MAJOR", "MINOR", "PATCH"):
        m = re.search(rf"^#define\s+OMNI_VERSION_{part}\s+([0-9]+)\s*$", text, re.MULTILINE)
        if not m:
            raise ValueError(f"{header_path} does not define OMNI_VERSION_{part}")
        nums[part] = int(m.group(1))

    strs: dict[str, str] = {}
    for part in ("PRERELEASE", "STRING"):
        m = re.search(
            rf'^#define\s+OMNI_VERSION_{part}\s+"([0-9A-Za-z.+-]*)"\s*$',
            text,
            re.MULTILINE,
        )
        if not m:
            raise ValueError(f"{header_path} does not define OMNI_VERSION_{part} as a string")
        strs[part] = m.group(1)

    base = f"{nums['MAJOR']}.{nums['MINOR']}.{nums['PATCH']}"
    prerelease = strs["PRERELEASE"]
    expected = base
    if prerelease:
        if not PRERELEASE_RE.match(prerelease):
            raise ValueError(f'OMNI_VERSION_PRERELEASE "{prerelease}" is not a SemVer pre-release')
        for ident in prerelease.split("."):
            if LEADING_ZERO_RE.match(ident):
                raise ValueError(
                    f'OMNI_VERSION_PRERELEASE "{prerelease}" has a numeric identifier with a leading zero'
                )
        expected = f"{base}-{prerelease}"

    if strs["STRING"] != expected:
        raise ValueError(
            f'{header_path}: OMNI_VERSION_STRING is "{strs["STRING"]}" '
            f'but the numbers make "{expected}"'
        )
    return expected, prerelease


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--header", type=pathlib.Path, default=DEFAULT_HEADER)
    parser.add_argument("--changelog", type=pathlib.Path, default=DEFAULT_CHANGELOG)
    parser.add_argument("--tag", default="", help="Git tag name (e.g. v1.0.0-rc.1) to validate")
    args = parser.parse_args()

    try:
        version, _ = read_version(args.header)
    except ValueError as exc:
        print(f"ERROR: {exc}", file=sys.stderr)
        return 1

    print(f"Version header: {version}")
    if args.tag:
        expected_tag = f"v{version}"
        if args.tag != expected_tag:
            print(
                f"ERROR: Tag {args.tag} does not match OMNI_VERSION_STRING {version}",
                file=sys.stderr,
            )
            return 1
        heading = f"## [{version}]"
        lines = args.changelog.read_text(encoding="utf-8").splitlines()
        if not any(line.startswith(heading) for line in lines):
            print(
                f"ERROR: {args.changelog} has no section starting with '{heading}'",
                file=sys.stderr,
            )
            return 1
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
