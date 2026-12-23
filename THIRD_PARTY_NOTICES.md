# RustSTA third-party notices

Project code is covered by the [Apache License 2.0](LICENSES/Apache-2.0.txt).
Retain [NOTICE](NOTICE) and all applicable upstream notices with copies.
Dependencies and external inputs keep their own terms.

## Timing evidence

The [RC results](docs/verification/rc-results.json) and
[SPEF results](docs/verification/spef-results.json) are timing observations
from their recorded cases. Preserve the distinction between local fixtures
and external input manifests. OpenSTA is a separate reference executable.
Liberty libraries, waveform data and design-specific parasitics require
their own provenance check before distribution.

The project specifications describe supported subsets of timing formats.
IEEE 1481 and vendor reference manuals remain external publications.

## Documentation site

The standalone Material site includes [browser dependency notices](docs/_tools/site-notices.txt).
Run `python3 docs/_tools/package_material.py .work/docs-site` after a
fresh strict build and before sharing the export. This checks the
reviewed theme files, removes unused search languages and the unused
favicon, and includes `license.txt`, `notice.txt` and `site-notices.txt`.
Keep all three files with a copy of the site.
