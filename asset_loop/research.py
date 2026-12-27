"""Collect attributed, reusable visual references from Wikimedia Commons."""
import html
import json
import re
import time
import urllib.error
import urllib.parse
import urllib.request
from pathlib import Path

API = "https://commons.wikimedia.org/w/api.php"


def fetch(url, limit=8_000_000):
    request = urllib.request.Request(url, headers={
        "User-Agent": "SimReadyResearch/0.1 (asset reference research)"
    })
    for attempt in range(3):
        try:
            with urllib.request.urlopen(request, timeout=35) as response:
                data = response.read(limit + 1)
            break
        except urllib.error.HTTPError as error:
            if error.code != 429 or attempt == 2:
                raise
            delay = error.headers.get("Retry-After", "")
            time.sleep(min(20, int(delay) if delay.isdigit() else 5 * (attempt + 1)))
    if len(data) > limit:
        raise ValueError("Response exceeds size limit")
    return data


def plain(value):
    return html.unescape(re.sub(r"<[^>]+>", "", str(value))).strip()


def collect(queries, folder, count=12):
    folder = Path(folder)
    folder.mkdir(parents=True, exist_ok=True)
    records, seen, errors = [], set(), []
    for query_index, query in enumerate(queries):
        if query_index > 0:
            time.sleep(0.5)
        params = dict(action="query", format="json", generator="search",
                      gsrsearch=query + " filetype:bitmap", gsrnamespace=6,
                      gsrlimit=min(50, count * 3), prop="imageinfo",
                      iiprop="url|size|extmetadata", iiurlwidth=768)
        try:
            result = json.loads(fetch(API + "?" + urllib.parse.urlencode(params)))
            if "error" in result:
                raise ValueError(result["error"].get("info", "Commons API error"))
            pages = result.get("query", {}).get("pages", {}).values()
            for page in sorted(pages, key=lambda p: p.get("index", 9999)):
                if re.search(r"icon|logo|symbol", page.get("title", ""), re.I):
                    continue
                info = (page.get("imageinfo") or [{}])[0]
                meta = info.get("extmetadata", {})
                field = lambda key: plain(meta.get(key, {}).get("value", ""))
                license_name = field("LicenseShortName")
                if not re.fullmatch(r"CC0|Public domain|CC BY(?:-SA)? [1-4]\.0", license_name, re.I):
                    continue
                url = info.get("thumburl", info.get("url", ""))
                if not url.startswith("https://upload.wikimedia.org/") or url in seen:
                    continue
                if info.get("mime") not in (None, "image/jpeg", "image/png"):
                    continue
                try:
                    data = fetch(url)
                    if data[:3] == b"\xff\xd8\xff":
                        ext = ".jpg"
                    elif data[:8] == b"\x89PNG\r\n\x1a\n":
                        ext = ".png"
                    else:
                        continue
                    name = f"ref_{len(records):03d}{ext}"
                    (folder / name).write_bytes(data)
                    records.append(dict(file=name, title=page["title"], query=query,
                                        source=info.get("descriptionurl", ""),
                                        license=license_name, author=field("Artist"),
                                        license_url=field("LicenseUrl")))
                    seen.add(url)
                except (OSError, ValueError) as error:
                    errors.append(str(error))
                if len(records) >= count:
                    break
        except (OSError, ValueError) as error:
            errors.append(f"{query}: {error}")
        if len(records) >= count:
            break
    (folder / "index.json").write_text(json.dumps(
        dict(records=records, errors=errors), ensure_ascii=False, indent=2), encoding="utf8")
    return records