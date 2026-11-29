#!/usr/bin/env python

"""
Verify a LaTeX build produced no LaTeX or xdvipdfmx warnings.

LaTeX warnings are read from the .log file of the final xelatex pass.
xdvipdfmx warnings are read from the .xdvipdfmx.log file written by latexmkrc.
"""

import argparse
import re
import sys
from pathlib import Path

LOG_WARNING_RGX = re.compile(
    r"""
    ^(?:
        # e.g., "LaTeX Warning:", "Package hyperref Warning:"
        (?:LaTeX|Package|Class|Module)\b.*Warning:
        # e.g., "Overfull \hbox (1.2pt too wide) in paragraph at lines 3--4"
        | (?:Over|Under)full\ \\[hv]box
        # Font is missing a glyph
        | Missing\ character:
    )
    # Rest of the line
    .*
    # Up to 9 continuation lines; warnings end at the first blank line
    (?:\n.*\S.*){0,9}
    """,
    re.MULTILINE | re.VERBOSE,
)
XDVIPDFMX_WARNING_RGX = re.compile(
    r"""
    # Warning prefix containing the program name (e.g., "xdvipdfmx:warning:")
    \S*:warning:
    # Rest of the line
    .*
    """,
    re.VERBOSE,
)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument(
        "jobname", help="LaTeX job name (e.g., controls-engineering-in-frc-ebook)"
    )
    jobname = parser.parse_args().jobname

    warnings = [
        f"[{log}] {warning}"
        for log, rgx in [
            (f"{jobname}.log", LOG_WARNING_RGX),
            (f"{jobname}.xdvipdfmx.log", XDVIPDFMX_WARNING_RGX),
        ]
        for warning in rgx.findall(
            Path(log).read_text(encoding="utf-8", errors="replace")
        )
    ]
    if warnings:
        print("\n\n".join(warnings))
        sys.exit(f"error: {len(warnings)} warning(s) in {jobname}")


if __name__ == "__main__":
    main()
