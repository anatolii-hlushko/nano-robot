"""Builds docs/build-guide.html from the repository's README.md.

The README is the build guide. The result is one self-contained page: the
photos and the demo video are embedded, so it can be opened, mailed or
copied anywhere. Links to files in this repository point to GitHub, so they
keep working outside the repo.

Run from anywhere:  python3 docs/build_html.py
Needs Python-Markdown (pip install markdown).
"""
import base64
import html
import mimetypes
import re
from pathlib import Path

import markdown

DOCS = Path(__file__).resolve().parent
ROOT = DOCS.parent
SOURCE = ROOT / "README.md"
OUTPUT = DOCS / "build-guide.html"
# The README shows a GIF preview linked to the video; the page plays the video itself.
VIDEO = "docs/media/demo.mp4"
REPO_URL = "https://github.com/anatolii-hlushko/nano_robot"
BRANCH = "main"

CSS = """
:root { --ink:#1d1d1f; --muted:#6e6e73; --line:#e3e3e6; --bg:#fff; --soft:#f6f6f8; --accent:#2f7d4f; }
@media (prefers-color-scheme: dark) {
  :root { --ink:#ececf0; --muted:#a0a0a8; --line:#34343a; --bg:#151517; --soft:#1f1f23; --accent:#5fc28a; }
}
* { box-sizing: border-box; }
html { scroll-padding-top: 16px; }
body { margin: 0; background: var(--bg); color: var(--ink);
       font: 16px/1.6 -apple-system, BlinkMacSystemFont, "Segoe UI", Roboto, sans-serif; }
.wrap { display: grid; grid-template-columns: 240px minmax(0, 820px); gap: 48px;
        max-width: 1160px; margin: 0 auto; padding: 40px 24px 80px; }
nav.toc { position: sticky; top: 24px; align-self: start; font-size: 14px; }
nav.toc .title { font-weight: 600; margin-bottom: 8px; }
nav.toc ul { list-style: none; margin: 0; padding: 0; }
nav.toc ul ul { padding-left: 14px; }
nav.toc a { display: block; padding: 3px 0; color: var(--muted); text-decoration: none; }
nav.toc a:hover { color: var(--accent); }
h1 { font-size: 34px; line-height: 1.2; margin: 0 0 8px; }
h2 { font-size: 24px; margin: 48px 0 12px; padding-top: 8px; border-top: 1px solid var(--line); }
h3 { font-size: 18px; margin: 28px 0 8px; }
p, ul, ol { margin: 0 0 14px; }
li { margin: 4px 0; }
a { color: var(--accent); }
code { font: 13.5px/1.4 ui-monospace, SFMono-Regular, Menlo, monospace;
       background: var(--soft); border: 1px solid var(--line); border-radius: 5px; padding: 1px 5px; }
pre { background: var(--soft); border: 1px solid var(--line); border-radius: 8px; padding: 12px 14px; overflow-x: auto; }
pre code { border: 0; padding: 0; background: none; }
table { border-collapse: collapse; width: 100%; margin: 0 0 18px; font-size: 14.5px; }
th, td { text-align: left; vertical-align: top; padding: 8px 10px; border-bottom: 1px solid var(--line); }
th { font-weight: 600; background: var(--soft); }
video.demo { display: block; width: 100%; max-width: 820px; border-radius: 10px; background: #000; margin: 8px 0 4px; }
table.photos th { display: none; }
table.photos td { border: 0; text-align: center; color: var(--muted); font-size: 13.5px; padding: 6px; width: 50%; }
table.photos img { width: 100%; max-width: 380px; height: auto; border-radius: 10px; display: block; margin: 0 auto; }
.meta { color: var(--muted); margin-bottom: 20px; }
@media (max-width: 860px) {
  .wrap { grid-template-columns: 1fr; gap: 0; padding-top: 24px; }
  nav.toc { position: static; margin-bottom: 24px; padding-bottom: 16px; border-bottom: 1px solid var(--line); }
}
@media print {
  nav.toc { display: none; }
  .wrap { display: block; max-width: none; padding: 0; }
  h2 { break-after: avoid; }
  table, img { break-inside: avoid; }
}
"""


def data_uri(rel_path: str) -> str:
    path = ROOT / rel_path
    mime = mimetypes.guess_type(path.name)[0] or "application/octet-stream"
    return f"data:{mime};base64," + base64.b64encode(path.read_bytes()).decode("ascii")


def embed_video(page: str) -> str:
    """Swaps the README's GIF preview (linked to the video) for the video itself."""
    video = (f'<video class="demo" controls autoplay muted loop playsinline '
             f'src="{data_uri(VIDEO)}"></video>')
    page = re.sub(r'<a href="' + re.escape(VIDEO) + r'"><img\b[^>]*></a>', video, page, count=1)
    # The caption describes the GIF; the page plays the whole video at normal speed.
    return re.sub(r"<em>([^<]*?), shown here at double speed\.\s*<a [^>]*>[^<]*</a>\.</em>",
                  r"<em>\1.</em>", page, count=1)


def embed_images(page: str) -> str:
    """Replaces <img src="relative/path"> with the file's bytes as a data URI."""
    return re.sub(r'(<img\b[^>]*\bsrc=")((?!data:|https?:)[^"]+)(")',
                  lambda m: m.group(1) + data_uri(m.group(2)) + m.group(3), page)


def link_repo_files(page: str) -> str:
    """Points relative links (files in this repo) to GitHub."""
    def repl(m):
        path, anchor = m.group(1), m.group(2) or ""
        kind = "tree" if path.endswith("/") else "blob"
        return f'href="{REPO_URL}/{kind}/{BRANCH}/{path.rstrip("/")}{anchor}"'
    return re.sub(r'href="((?!https?:|mailto:|data:|#)[^"#]+)(#[^"]*)?"', repl, page)


def main():
    md = markdown.Markdown(extensions=["tables", "fenced_code", "sane_lists", "toc"],
                           extension_configs={"toc": {"toc_depth": "2-3"}})
    body = md.convert(SOURCE.read_text(encoding="utf-8"))

    # The first table holds the photos: style it as a gallery.
    body = body.replace("<table>", '<table class="photos">', 1)
    # The date line is metadata; its pointer to this very page is dropped.
    body = re.sub(r"<p>(Last updated:.*?Firmware version: [0-9.]+\.).*?</p>",
                  r'<p class="meta">\1</p>', body, count=1, flags=re.S)
    body = embed_video(body)
    body = embed_images(link_repo_files(body))

    title = html.escape(re.search(r"<h1[^>]*>(.*?)</h1>", body).group(1))
    page = f"""<!DOCTYPE html>
<html lang="en">
<head>
<meta charset="utf-8">
<meta name="viewport" content="width=device-width, initial-scale=1">
<title>{title}</title>
<style>{CSS}</style>
</head>
<body>
<div class="wrap">
<nav class="toc"><div class="title">Contents</div>{md.toc}</nav>
<main>
{body}
</main>
</div>
</body>
</html>
"""
    OUTPUT.write_text(page, encoding="utf-8")
    print(f"Wrote {OUTPUT.relative_to(DOCS.parent)} ({OUTPUT.stat().st_size // 1024} KB)")


if __name__ == "__main__":
    main()
