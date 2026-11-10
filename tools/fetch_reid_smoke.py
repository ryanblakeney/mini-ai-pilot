#!/usr/bin/env python3
"""Fetch a small free-licensed PERSON photo set from Wikimedia Commons for offline ReID threshold tuning.

Private eval data: images are stored OUTSIDE the repo (default ~/datasets/reid-smoke/img) and are
never committed. Uses only the stdlib (urllib, json). Commons hosts free-licensed media by
definition; license short-names are recorded in the printed summary for transparency.

Usage: python3 tools/fetch_reid_smoke.py [--out DIR] [--per-query 8]
"""
import argparse
import json
import os
import re
import sys
import time
import urllib.parse
import urllib.request

API = "https://commons.wikimedia.org/w/api.php"
UA = "DroneRelayReidEval/0.5 (research; contact: ryan.blakeney@example.com)"
QUERIES = [
    "woman walking city street",
    "man walking outdoors",
    "cyclist bicycle riding",
    "hiker backpack mountain",
    "girl playing playground",
]
# Commons search matches anywhere in the file metadata, so plain landscape/fern/shots and
# trail signs come back for "hiker trail"-style queries. Requiring a person word in the FILE
# TITLE is a cheap proxy for "a person is the subject" (full/half body), per the eval spec.
PERSON_WORDS = (
    "man", "woman", "men", "women", "person", "people", "girl", "boy", "child", "kid",
    "lady", "guy", "hiker", "cyclist", "pedestrian", "runner", "jogger", "skater",
    "biker", "rider", "walker", "tourist", "baby", "toddler", "portrait", "dancer",
    "farmer", "fisherman", "soldier", "student", "player", "skier", "swimmer", "climber",
)


def slug(s: str) -> str:
    return re.sub(r"[^a-z0-9]+", "_", s.lower()).strip("_")[:48]


def api_get(params: dict) -> dict:
    q = dict(params)
    q["format"] = "json"
    url = API + "?" + urllib.parse.urlencode(q)
    req = urllib.request.Request(url, headers={"User-Agent": UA})
    with urllib.request.urlopen(req, timeout=30) as r:
        return json.loads(r.read().decode("utf-8"))


def search_jpegs(query: str, want: int):
    """Return up to `want` dicts {title, url, license} for jpeg files matching query (>= 400 px thumb width)."""
    data = api_get({
        "action": "query",
        "generator": "search",
        "gsrsearch": query,
        "gsrnamespace": "6",
        "gsrlimit": str(want * 4),          # over-fetch: many hits are gifs/pngs/diagrams
        "prop": "imageinfo",
        "iiprop": "url|extmetadata|mime|size",
        "iiurlwidth": "800",
    })
    pages = (data.get("query") or {}).get("pages") or {}
    out = []
    for page in sorted(pages.values(), key=lambda p: p.get("index", 1 << 30)):
        info = (page.get("imageinfo") or [{}])[0]
        if info.get("mime") != "image/jpeg":
            continue
        if int(info.get("width") or 0) < 400:
            continue
        title = page.get("title", "untitled")
        if not any(w in title.lower() for w in PERSON_WORDS):
            continue
        em = info.get("extmetadata") or {}
        lic = (em.get("LicenseShortName") or {}).get("value", "?")
        lic = re.sub(r"<[^>]+>", "", lic)
        url = (info.get("thumburl") or info.get("url") or "").split("?")[0]   # 800 px rendition; utm-stamped urls 403 on upload.wikimedia
        if url:
            out.append({"title": page.get("title", "untitled"), "url": url, "license": lic})
        if len(out) >= want:
            break
    return out


def download(url: str, dest: str) -> bool:
    for attempt in (1, 2):
        try:
            req = urllib.request.Request(url, headers={"User-Agent": UA})
            with urllib.request.urlopen(req, timeout=45) as r:
                blob = r.read()
            if len(blob) < 20_000:          # thumbnails that tiny are logos/icons, not people
                print(f"  SKIP too small ({len(blob)} B): {url}", file=sys.stderr)
                return False
            with open(dest, "wb") as f:
                f.write(blob)
            return True
        except Exception as e:               # noqa: BLE001 - report, don't crash the sweep
            if attempt == 1:
                time.sleep(2)
            else:
                print(f"  FAIL {url}: {e}", file=sys.stderr)
    return False


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--out", default=os.path.expanduser("~/datasets/reid-smoke/img"))
    ap.add_argument("--per-query", type=int, default=8)
    args = ap.parse_args()

    saved, failures = 0, []
    for query in QUERIES:
        qdir = os.path.join(args.out, slug(query))
        os.makedirs(qdir, exist_ok=True)
        print(f"== query: {query!r}")
        try:
            hits = search_jpegs(query, args.per_query)
        except Exception as e:               # noqa: BLE001
            failures.append(f"search {query!r}: {e}")
            time.sleep(1.0)
            continue
        print(f"   {len(hits)} jpeg candidates")
        for i, h in enumerate(hits):
            dest = os.path.join(qdir, f"{i:02d}_{slug(h['title'].replace('File:', '', 1))}.jpg")
            if os.path.exists(dest) or download(h["url"], dest):
                if not os.path.exists(dest):
                    failures.append(f"download {h['url']}")
                else:
                    saved += 1
                    print(f"   [{saved:02d}] {os.path.basename(dest)}  lic={h['license']}")
            time.sleep(1.0)                  # be polite to the API / CDN
        time.sleep(1.0)

    print(f"\nRESULT saved={saved} failures={len(failures)} out={args.out}")
    for f_ in failures:
        print(f"  failure: {f_}")
    return 0 if saved > 0 else 1


if __name__ == "__main__":
    sys.exit(main())
