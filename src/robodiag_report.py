"""Diagnostic report export and history trend analysis.

Stdlib-only (no ROS 2, no rich). Takes the data the harness already stores
(``HistoryStore`` rows, a session conclusion) and renders Markdown / HTML, or
looks for degradation in the test history.
"""

from __future__ import annotations

import base64
import html
import json
from collections import defaultdict
from datetime import datetime, timezone
from pathlib import Path
from typing import Any

SEVERITY = {"PASS": 0, "NOT_SUPPORTED": 0, "SKIP": 1, "INCONCLUSIVE": 1, "WARN": 2, "FAIL": 3}
_BADGE = {"PASS": "✅", "NOT_SUPPORTED": "➖", "SKIP": "⏭️", "WARN": "⚠️", "FAIL": "❌"}


# ──────────────────────────────────────────────────────────────────────────────
# Trend analysis
# ──────────────────────────────────────────────────────────────────────────────
def analyze_trend(rows: list[dict[str, Any]], streak: int = 3, window: int = 10) -> list[dict[str, Any]]:
    """Find degrading tests in history ``rows`` (any order; need ``test_id``/``result``/``started_at``).

    Alert kinds:
      * ``fail_streak``  - the last ``streak`` runs of a test all FAILed
      * ``regression``   - the latest run is worse than the previous one (e.g. PASS -> FAIL)
      * ``worsening``    - the failure/warning rate of the latest half-window is clearly above the earlier half
      * ``slowing``      - median duration of the latest half-window is >2x the earlier half (min 500 ms)
    """
    by_test: dict[str, list[dict[str, Any]]] = defaultdict(list)
    for r in sorted(rows, key=lambda x: (x.get("started_at", ""), x.get("id", 0))):
        by_test[r["test_id"]].append(r)

    alerts: list[dict[str, Any]] = []
    for test_id, runs in by_test.items():
        runs = runs[-max(window, streak):]
        results = [r["result"] for r in runs]
        sev = [SEVERITY.get(x, 3) for x in results]
        last = results[-1]

        if len(runs) >= streak and all(x == "FAIL" for x in results[-streak:]):
            alerts.append({"test_id": test_id, "kind": "fail_streak", "level": "FAIL",
                           "message": f"{test_id} failed the last {streak} runs in a row"})
        elif len(sev) >= 2 and sev[-1] > sev[-2] and sev[-1] >= 2:
            alerts.append({"test_id": test_id, "kind": "regression", "level": last,
                           "message": f"{test_id} regressed: {results[-2]} -> {last}"})

        if len(runs) >= 6:
            half = len(runs) // 2
            early, late = sev[:half], sev[half:]
            e_rate = sum(1 for x in early if x >= 2) / len(early)
            l_rate = sum(1 for x in late if x >= 2) / len(late)
            if l_rate - e_rate >= 0.34:
                alerts.append({"test_id": test_id, "kind": "worsening", "level": "WARN",
                               "message": f"{test_id} problem rate rose from {e_rate:.0%} to {l_rate:.0%}"})
            d_early = sorted(r.get("duration_ms", 0) for r in runs[:half])
            d_late = sorted(r.get("duration_ms", 0) for r in runs[half:])
            m_early, m_late = d_early[len(d_early) // 2], d_late[len(d_late) // 2]
            if m_late >= 500 and m_early > 0 and m_late > 2 * m_early:
                alerts.append({"test_id": test_id, "kind": "slowing", "level": "WARN",
                               "message": f"{test_id} median duration grew {m_early} ms -> {m_late} ms"})
    alerts.sort(key=lambda a: (-SEVERITY.get(a["level"], 3), a["test_id"]))
    return alerts


def format_trend(rows: list[dict[str, Any]], alerts: list[dict[str, Any]]) -> str:
    """Plain-text trend summary: per-test result strip (oldest -> newest) plus alerts."""
    by_test: dict[str, list[str]] = defaultdict(list)
    for r in sorted(rows, key=lambda x: (x.get("started_at", ""), x.get("id", 0))):
        by_test[r["test_id"]].append(r["result"])
    if not by_test:
        return "No test history yet."
    glyph = {"PASS": ".", "NOT_SUPPORTED": "-", "SKIP": "s", "INCONCLUSIVE": "?", "WARN": "W", "FAIL": "F"}
    lines = ["Result history per test (oldest → newest; . pass  W warn  F fail  s skip):"]
    for test_id in sorted(by_test):
        strip = "".join(glyph.get(x, "?") for x in by_test[test_id][-20:])
        lines.append(f"  {test_id:<28} {strip}")
    lines.append("")
    if alerts:
        lines.append("Alerts:")
        lines += [f"  [{a['level']}] {a['message']}" for a in alerts]
    else:
        lines.append("No degradation detected.")
    return "\n".join(lines)


# ──────────────────────────────────────────────────────────────────────────────
# Report rendering
# ──────────────────────────────────────────────────────────────────────────────
def latest_per_test(rows: list[dict[str, Any]], since: str | None = None) -> list[dict[str, Any]]:
    """Newest run of each test; ``since`` (ISO timestamp) drops runs that started earlier (e.g. older sessions)."""
    latest: dict[str, dict[str, Any]] = {}
    for r in sorted(rows, key=lambda x: (x.get("started_at", ""), x.get("id", 0))):
        if since and r.get("started_at", "") < since:
            continue
        latest[r["test_id"]] = r
    return list(latest.values())


def _flat_evidence(evidence: list[Any]) -> list[dict[str, Any]]:
    """Composite tests (system_health) store whole sub-results as evidence; unwrap them into plain items."""
    out: list[dict[str, Any]] = []
    for e in evidence or []:
        if isinstance(e, dict) and "evidence" in e and "metric" not in e:
            out += _flat_evidence(e["evidence"])
        elif isinstance(e, dict):
            out.append(e)
    return out


def _short(value: Any, limit: int = 300) -> str:
    text = value if isinstance(value, str) else json.dumps(value, ensure_ascii=False, default=str)
    return text if len(text) <= limit else text[: limit - 1] + "…"


def summarize_results(results: list[dict[str, Any]]) -> dict[str, Any]:
    counts: dict[str, int] = defaultdict(int)
    for row in results:
        counts[row["result"]] += 1
    applicable = len(results) - counts.get("NOT_SUPPORTED", 0)
    evaluated = sum(counts.get(key, 0) for key in ("PASS", "WARN", "FAIL"))
    overall = next((key for key in ("FAIL", "WARN", "PASS") if key in counts), "INCONCLUSIVE")
    if counts.keys() - SEVERITY.keys():
        overall = "FAIL"
    coverage = {"evaluated": evaluated, "applicable": applicable,
                "percent": round(100 * evaluated / applicable, 1) if applicable else 0.0}
    if len(results) == 1 and results[0].get("test_id") == "system_health":
        subtests = [r for r in results[0].get("evidence", []) if "result" in r and r.get("test_id") != "system_health"]
        if subtests:
            coverage = summarize_results(subtests)["coverage"]
    return {
        "overall": overall,
        "counts": dict(counts),
        "coverage": coverage,
    }


def _overall(results: list[dict[str, Any]]) -> str:
    return summarize_results(results)["overall"]


def format_coverage(data: dict[str, Any]) -> str:
    c = data["coverage"]
    return f"Coverage: {c['percent']:g}% ({c['evaluated']}/{c['applicable']})"


def build_report_data(
    results: list[dict[str, Any]],
    conclusion: str | None = None,
    meta: dict[str, Any] | None = None,
    host: dict[str, Any] | None = None,
    alerts: list[dict[str, Any]] | None = None,
) -> dict[str, Any]:
    """``results`` are full test-result dicts (``test_id``, ``result``, ``summary``, ``evidence``...)."""
    return {
        "generated_at": datetime.now(timezone.utc).astimezone().isoformat(timespec="seconds"),
        "meta": meta or {},
        **summarize_results(results),
        "results": results,
        "conclusion": conclusion or "",
        "host": host or {},
        "alerts": alerts or [],
    }


def render_markdown(data: dict[str, Any]) -> str:
    out = ["# RoboDiag diagnostic report", "", f"- Generated: {data['generated_at']}",
           f"- Overall: {_BADGE.get(data['overall'], '')} **{data['overall']}**", f"- {format_coverage(data)}"]
    for k, v in data["meta"].items():
        out.append(f"- {k}: {v}")
    out.append("- Counts: " + (", ".join(f"{k} {v}" for k, v in sorted(data["counts"].items())) or "none"))
    if data["conclusion"]:
        out += ["", "## Diagnosis", "", data["conclusion"].strip()]
    if data["alerts"]:
        out += ["", "## Trend alerts", ""] + [f"- **{a['level']}** {a['message']}" for a in data["alerts"]]
    out += ["", "## Test results", "", "| Test | When | Result | Duration | Summary |", "|---|---|---|---|---|"]
    for r in data["results"]:
        summary = r["summary"].replace("|", "\\|").replace("\n", " ")
        out.append(f"| {r['test_id']} | {r.get('started_at', '')} | {_BADGE.get(r['result'], '')} {r['result']} | {r.get('duration_ms', 0)} ms | {summary} |")
    ev_blocks = []
    for r in data["results"]:
        evidence = _flat_evidence(r.get("evidence"))
        if evidence:
            ev_blocks.append(f"### {r['test_id']}\n")
            for e in evidence:
                ev_blocks.append(f"- `{e.get('source', '?')}` · {e.get('metric', '?')} ({e.get('quality', 'measured')}): "
                                 f"`{_short(e.get('value'))}`")
            ev_blocks.append("")
    if ev_blocks:
        out += ["", "## Evidence", ""] + ev_blocks
    if data["host"]:
        out += ["## Host resources", "", "```json", json.dumps(data["host"], indent=2, ensure_ascii=False), "```", ""]
    return "\n".join(out).rstrip() + "\n"


def _asset_path(*parts: str) -> Path:
    """Resolve report assets in both source checkouts and installed wheels."""
    return Path(__file__).parent.joinpath("robodiag_assets", *parts)


def _embedded_font() -> str:
    """Return a base64 @font-face for the bundled Comfortaa brand font, or '' when missing."""
    try:
        font = _asset_path("fonts", "Comfortaa.ttf")
        if font.exists():
            payload = base64.b64encode(font.read_bytes()).decode("ascii")
            return (
                "@font-face{font-family:'Comfortaa';"
                f"src:url(data:font/truetype;base64,{payload}) format('truetype');"
                "font-weight:100 900;font-style:normal}"
            )
    except OSError:
        pass
    return ""


def _embedded_logo() -> str:
    """Return a base64 data-URI for the bundled Robodiag mark, or '' when missing."""
    try:
        mark = _asset_path("brand", "robodiag-mark.png")
        if mark.exists():
            payload = base64.b64encode(mark.read_bytes()).decode("ascii")
            return f"data:image/png;base64,{payload}"
    except OSError:
        pass
    return ""


def _embedded_ximai_font() -> str:
    """Return a base64 @font-face for the bundled XiMaiTi (喜脉体) display face, or ''."""
    try:
        font = _asset_path("fonts", "ximaiti-regular.woff2")
        if font.exists():
            payload = base64.b64encode(font.read_bytes()).decode("ascii")
            return (
                "@font-face{font-family:'XiMaiTi';"
                f"src:url(data:font/woff2;base64,{payload}) format('woff2');"
                "font-weight:400 900;font-style:normal;font-display:swap}"
            )
    except OSError:
        pass
    return ""


# Robodiag Studio visual language: purple primary #9B6FB0, Comfortaa headings,
# slate-50 canvas with white rounded cards. Kept as a plain string so it does not
# collide with f-string braces.
_REPORT_CSS = """
:root{--purple:#9B6FB0;--purple-dark:#7d5591;--bg:#f8fafc;--card:#ffffff;--border:#e2e8f0;--text:#1f2937;--muted:#64748b;--mono:'JetBrains Mono','Fira Code',ui-monospace,monospace}
*{box-sizing:border-box}
body{margin:0;background:var(--bg);color:var(--text);font-family:-apple-system,'Segoe UI',Roboto,system-ui,sans-serif;line-height:1.6;font-size:14px}
.wrap{max-width:960px;margin:0 auto;padding:2rem 1rem 4rem}
.brand{display:flex;align-items:center;gap:.9rem;margin-bottom:1.4rem}
.logo{height:38px;flex-shrink:0}
h1{font-family:'XiMaiTi','Comfortaa',sans-serif;font-weight:700;color:var(--purple);font-size:1.9rem;margin:0}
.subtitle{color:var(--muted);font-size:.85rem;margin:.1rem 0 0}
h2{font-family:'Comfortaa',sans-serif;font-weight:700;color:var(--purple-dark);font-size:1.05rem;margin:1.5rem 0 .5rem}
.card{background:var(--card);border:1px solid var(--border);border-radius:12px;padding:1rem 1.25rem;margin-bottom:1rem;box-shadow:0 1px 2px rgba(0,0,0,.04)}
.overall{display:flex;align-items:center;gap:1rem;flex-wrap:wrap}
.overall-label{font-family:'Comfortaa',sans-serif;font-weight:700;color:var(--muted);text-transform:uppercase;letter-spacing:.04em;font-size:.8rem}
.counts{color:var(--muted);font-size:.85rem}
.count{color:var(--muted);margin-right:.75rem}
table{width:100%;border-collapse:collapse}
th,td{text-align:left;padding:8px 10px;border-bottom:1px solid var(--border);vertical-align:top;font-size:.9rem}
th{color:var(--muted);font-weight:600;font-size:.78rem;text-transform:uppercase;letter-spacing:.03em;border-bottom:2px solid var(--border)}
tr:last-child td{border-bottom:none}
.badge{display:inline-block;padding:2px 9px;border-radius:999px;font-size:.74rem;font-weight:600;line-height:1.5;border:1px solid;white-space:nowrap}
.badge.PASS{background:#ecfdf5;color:#15803d;border-color:#bbf7d0}
.badge.WARN{background:#fffbeb;color:#b45309;border-color:#fde68a}
.badge.FAIL{background:#fef2f2;color:#dc2626;border-color:#fecaca}
.badge.SKIP,.badge.INCONCLUSIVE{background:#f1f5f9;color:#64748b;border-color:#e2e8f0}
.badge.NOT_SUPPORTED{background:#f8fafc;color:#94a3b8;border-color:#e2e8f0}
code{font-family:var(--mono);background:#f1f5f9;padding:1px 5px;border-radius:4px;font-size:.85em}
pre{background:#0f1117;color:#d7dae0;padding:1rem;border-radius:8px;overflow-x:auto;font-family:var(--mono);font-size:.85em;white-space:pre-wrap;margin:0}
.mono{font-family:var(--mono);font-size:.85em}
.muted{color:var(--muted)}
.nowrap{white-space:nowrap}
.meta{display:flex;gap:.75rem;padding:2px 0}
.meta .muted{min-width:10rem}
ul{margin:.4rem 0 .4rem 1.2rem;padding:0}
ul li{margin:2px 0}
.footer{margin-top:2rem;color:var(--muted);font-size:.78rem;text-align:center}
"""


def render_html(data: dict[str, Any]) -> str:
    esc = html.escape

    def badge(result: str) -> str:
        return f"<span class='badge {result}'>{esc(result)}</span>"

    rows = "".join(
        f"<tr><td class='mono'>{esc(r['test_id'])}</td>"
        f"<td class='nowrap muted'>{esc(str(r.get('started_at', '')))}</td>"
        f"<td>{badge(r['result'])}</td>"
        f"<td class='nowrap'>{r.get('duration_ms', 0)} ms</td>"
        f"<td>{esc(r['summary'])}</td></tr>"
        for r in data["results"]
    )

    counts = "".join(
        badge(k) + f"<span class='count'>×{v}</span>"
        for k, v in sorted(data["counts"].items())
    ) or "<span class='muted'>no results</span>"

    evidence = ""
    for r in data["results"]:
        items = _flat_evidence(r.get("evidence"))
        if items:
            lis = "".join(
                f"<li><code>{esc(str(e.get('source', '?')))}</code> · {esc(str(e.get('metric', '?')))}: "
                f"<code>{esc(_short(e.get('value')))}</code></li>"
                for e in items
            )
            evidence += f"<h2>{esc(r['test_id'])}</h2><ul>{lis}</ul>"

    alerts = "".join(f"<li><b>{esc(a['level'])}</b> {esc(a['message'])}</li>" for a in data["alerts"])
    meta = "".join(
        f"<div class='meta'><span class='muted'>{esc(str(k))}</span><span>{esc(str(v))}</span></div>"
        for k, v in data["meta"].items()
    )
    conclusion = (
        f"<h2>Diagnosis</h2><div class='card'><pre>{esc(data['conclusion'].strip())}</pre></div>"
        if data["conclusion"] else ""
    )
    host = (
        f"<h2>Host resources</h2><div class='card'><pre>{esc(json.dumps(data['host'], indent=2, ensure_ascii=False))}</pre></div>"
        if data["host"] else ""
    )

    return f"""<!doctype html>
<html lang="en"><head><meta charset="utf-8"><meta name="viewport" content="width=device-width,initial-scale=1">
<title>Robodiag diagnostic report</title>
<style>{_embedded_font()}{_embedded_ximai_font()}{_REPORT_CSS}</style></head><body>
<div class="wrap">
<div class="brand">
<img class="logo" src="{_embedded_logo()}" alt="Robodiag" />
<div><h1>Robodiag</h1><div class="subtitle">Diagnostic report · {esc(data['generated_at'])}</div></div>
</div>
<div class="card overall"><div class="overall-label">Overall</div><div class="overall-value">{badge(data['overall'])}</div><div>{format_coverage(data)}</div><div class="counts">{counts}</div></div>
{meta and f'<div class="card">{meta}</div>'}
{conclusion}
{f'<h2>Trend alerts</h2><div class="card"><ul>{alerts}</ul></div>' if alerts else ''}
<h2>Test results</h2>
<div class="card"><table><tr><th>Test</th><th>When</th><th>Result</th><th>Duration</th><th>Summary</th></tr>{rows}</table></div>
{f'<h2>Evidence</h2><div class="card">{evidence}</div>' if evidence else ''}
{host}
<div class="footer">Robodiag · generated offline from measured evidence</div>
</div>
</body></html>
"""


def write_report(data: dict[str, Any], path: str | Path | None = None, fmt: str = "md") -> Path:
    """Write the report; ``fmt`` is ``md`` or ``html`` (a path suffix overrides it). Returns the path."""
    fmt = fmt.lower()
    if path is None:
        stamp = datetime.now().strftime("%Y%m%d-%H%M%S-%f")
        path = Path.home() / ".robodiag" / "reports" / f"report-{stamp}.{'html' if fmt == 'html' else 'md'}"
    path = Path(path).expanduser()
    if path.suffix.lower() in (".html", ".htm"):
        fmt = "html"
    elif path.suffix.lower() in (".md", ".markdown"):
        fmt = "md"
    if fmt not in ("md", "html"):
        raise ValueError("format must be 'md' or 'html'")
    path.parent.mkdir(parents=True, exist_ok=True)
    path.write_text(render_html(data) if fmt == "html" else render_markdown(data), encoding="utf-8")
    return path
