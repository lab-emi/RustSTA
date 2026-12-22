# SPDX-License-Identifier: Apache-2.0
# SPDX-FileCopyrightText: 2026 RustSTA contributors
"""Resolve links in the two standalone verification reports after rendering."""

import argparse
from html import escape
from pathlib import Path
import posixpath
import re
from urllib.parse import quote, unquote, urlsplit, urlunsplit

import yaml


def rewrite_report(docs, site, directory_urls, name):
    source = docs / "verification" / name
    if source.stat().st_size > 1024 * 1024:
        raise ValueError("SPEF report byte budget exceeded")
    output = site / source.relative_to(docs)

    if output.resolve() != output or not output.is_file():
        raise ValueError(f"missing or unsafe output for {name}")

    def resolve(match):
        url = urlsplit(match.group(1))
        if url.scheme or url.netloc or not url.path:
            return match.group(0)
        target = (source.parent / unquote(url.path)).resolve()
        if not target.is_file():
            return match.group(0)
        if target.is_relative_to(docs) and target.suffix == ".md":
            rel = target.relative_to(docs).with_suffix("").as_posix()
            destination = rel + "/" if directory_urls else rel + ".html"
            path = posixpath.relpath(destination, source.parent.relative_to(docs).as_posix())
            if directory_urls:
                path += "/"
            link = urlunsplit(("", "", path, url.query, url.fragment))
        elif target.is_relative_to(docs.parent) and not target.is_relative_to(docs):
            path = quote(target.relative_to(docs.parent).as_posix(), safe="/")
            link = urlunsplit(("https", "github.com", f"/lab-emi/RustSTA/blob/main/{path}",
                               url.query, url.fragment))
        else:
            return match.group(0)
        return f'href="{escape(link, quote=True)}"'

    output.write_text(re.sub(r'href="([^"\s]+)"', resolve, source.read_text(encoding="utf-8")),
                      encoding="utf-8")


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("site", type=Path)
    site = parser.parse_args().site.resolve(strict=True)
    docs = Path(__file__).resolve().parents[1]
    if site.is_relative_to(docs):
        raise ValueError("refusing to overwrite source reports")
    config = yaml.safe_load((docs / "mkdocs.yml").read_text(encoding="utf-8"))
    for name in ("spef-report.html", "rc-report.html"):
        rewrite_report(docs, site, config.get("use_directory_urls", True), name)


if __name__ == "__main__":
    main()
