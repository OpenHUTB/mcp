"""Offline, read-only manual. Serve only the documented pages and attachments."""
from html import escape
from pathlib import Path
import re
from urllib.parse import quote, unquote

from fastapi import APIRouter, HTTPException
from fastapi.responses import FileResponse, HTMLResponse

router = APIRouter()
ROOT = Path(__file__).resolve().parents[2]
GUIDE = ROOT / "docs/vln"
VLN = ROOT / "vln"
PAGES = {"guide": GUIDE / "用户使用手册.md", "setup": GUIDE / "部署与验收.md",
         "models": GUIDE / "Town10HD-model.md", "license": VLN / "THIRD_PARTY_NOTICES.md",
         "resources": VLN / "RESOURCES.md", "cli": VLN / "README.md",
         "design": VLN / "Town10HD-VLN技术路线.md"}
FILES = {name: GUIDE / "images" / name for name in
         ("导航入口.png", "导航设置.png", "地图预览.png", "地图直达.png", "环境检查.png", "视觉导航.png")}
FILES.update({Path(name).name: VLN / name for name in (
    "CITATION.cff", "LICENSE", "licenses/Apple-MobileCLIP.txt", "licenses/AGPL-3.0.txt",
    "licenses/CARLA-assets.txt", "licenses/MCP-Python-SDK-MIT.txt", "map_data/Town10HD.json",
    "requirements-map.txt", "requirements-mcp.txt", "requirements.txt")})


@router.get("/vln/guide-files/{name}")
def manual_asset(name: str):
    file = FILES.get(name)
    if not file or not file.is_file():
        raise HTTPException(404)
    return FileResponse(file, media_type="image/png" if file.suffix == ".png" else "text/plain",
                        headers={"X-Content-Type-Options": "nosniff"})


@router.get("/vln/manual")
def manual(page: str = "guide"):
    path = PAGES.get(page)
    if not path or not path.is_file():
        raise HTTPException(404, "未找到这份手册。")
    from markdown_it import MarkdownIt
    from lxml import html

    source = path.read_text(encoding="utf8")
    source = re.sub(r"^</?details>\s*$", "", source, flags=re.M)
    source = re.sub(r"<summary>(.*?)</summary>", r"**\1**", source)
    md = MarkdownIt("commonmark", {"html": False}).enable("table")
    article = html.fragment_fromstring(md.render(source), create_parent="article")
    links = {p: "/vln/manual?page=" + key for key, p in PAGES.items()}
    links.update({p: "/vln/guide-files/" + quote(name) for name, p in FILES.items()})
    for tag, attr in (("a", "href"), ("img", "src")):
        for node in list(article.iter(tag)):
            target, sep, fragment = node.get(attr, "").partition("#")
            if not target or (tag == "a" and target.startswith(("https://", "http://"))):
                continue
            url = links.get((path.parent / unquote(target)).resolve())
            if url:
                node.set(attr, url + sep + fragment)
            elif tag == "a":
                node.drop_tag()  # Code references stay as text, never serve local Python files.
            else:
                node.attrib.pop(attr, None)
    for node in article.xpath(".//h2 | .//h3"):
        node.set("id", re.sub(r"[^\w\u4e00-\u9fff -]", "", node.text_content().lower()).replace(" ", "-"))
    title = escape(article.findtext("h1") or "导航使用手册")
    body = html.tostring(article, encoding="unicode")
    return HTMLResponse(f"""<!doctype html><html lang="zh-CN"><head><meta charset="utf-8">
<meta name="viewport" content="width=device-width,initial-scale=1"><title>{title}</title>
<link rel="stylesheet" href="/assets/vln/vln_installer.css"></head><body class="vln-doc">
<nav><a href="/vln/manual">无人机导航 · 使用手册</a><a href="/vln/manual#常见问题">常见问题</a></nav>
{body}</body></html>""", headers={"Content-Security-Policy":
        "default-src 'none'; style-src 'self'; img-src 'self'; base-uri 'none'; frame-ancestors 'none'"})
