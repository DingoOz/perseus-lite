"""Formal US military aligned After Action Report (AAR) generator via local Ollama LLM."""

from __future__ import annotations

import argparse
from dataclasses import dataclass
import json
from pathlib import Path
import re
from typing import Any
import urllib.error
import urllib.request

from perseus_mission_planner.mission_core import format_military_dtg
from perseus_mission_planner.pdf_export import render_aar_pdf


@dataclass(frozen=True)
class AarResult:
    """Output paths and metadata from an AAR generation run."""

    md_path: Path
    pdf_path: Path
    model_used: str
    llm_used: bool
    note: str = ''


def list_ollama_models(
    ollama_url: str = 'http://localhost:11434', timeout_s: float = 3.0
) -> list[str]:
    """Query local Ollama server for available model tags."""
    url = ollama_url.rstrip('/') + '/api/tags'
    try:
        req = urllib.request.Request(url, method='GET')
        with urllib.request.urlopen(req, timeout=timeout_s) as resp:
            payload = json.loads(resp.read().decode('utf-8'))
        models = [
            str(m.get('name', '')).strip()
            for m in payload.get('models', [])
            if m.get('name')
        ]
        return models
    except Exception:  # noqa: BLE001
        return []


def resolve_ollama_model(
    ollama_url: str, preferred_model: str
) -> tuple[str | None, list[str], str]:
    """Pick preferred Ollama model if installed, else best available local fallback."""
    available = list_ollama_models(ollama_url)
    if not available:
        return (
            None,
            [],
            f'Ollama not reachable or no models installed at {ollama_url}.',
        )

    pref = preferred_model.strip()
    if pref in available:
        return pref, available, ''

    # Prefix match (e.g. 'qwen3.5:4b' matching 'qwen3.5:4b-instruct' or 'qwen3.5')
    pref_base = pref.split(':')[0].lower()
    for candidate in available:
        if candidate.lower().startswith(pref_base):
            return (
                candidate,
                available,
                f'Preferred model "{pref}" not pulled; using "{candidate}".',
            )

    # Fallback to first installed local model
    fallback = available[0]
    return (
        fallback,
        available,
        (
            f'Preferred model "{pref}" not installed (run `ollama pull {pref}`); '
            f'fell back to installed local model "{fallback}".'
        ),
    )


def _strip_think_tags(text: str) -> str:
    """Remove <think>...</think> reasoning blocks emitted by thinking models."""
    return re.sub(
        r'<think>.*?</think>', '', text, flags=re.DOTALL | re.IGNORECASE
    ).strip()


def _extract_json_object(text: str) -> dict[str, Any] | None:
    """Extract the first JSON object from an LLM response string."""
    cleaned = _strip_think_tags(text)
    # Strip markdown code fences if present
    cleaned = re.sub(r'^```(?:json)?\s*', '', cleaned)
    cleaned = re.sub(r'\s*```$', '', cleaned)
    start = cleaned.find('{')
    end = cleaned.rfind('}')
    if start < 0 or end <= start:
        return None
    try:
        parsed = json.loads(cleaned[start : end + 1])
        return parsed if isinstance(parsed, dict) else None
    except json.JSONDecodeError:
        return None


def _build_llm_prompt(mission_data: dict[str, Any]) -> str:
    """Construct a doctrinal US Army TC 25-20 / FM 7-0 analysis prompt."""
    counts = mission_data.get('waypoint_counts') or {}
    waypoints = mission_data.get('waypoints') or []
    captures = mission_data.get('captures') or []
    events = mission_data.get('events') or []

    wp_lines = [
        f'- {w.get("name")}: pos=({w.get("x")}, {w.get("y")}), status={w.get("status")}, '
        f'attempts={w.get("attempts")}, duration={w.get("duration_s")}s, reason={w.get("reason") or "none"}'
        for w in waypoints
    ]
    cap_lines = [
        f'- #{c.get("capture_id")} [{str(c.get("category")).upper()}] {c.get("label")} '
        f'({float(c.get("confidence", 0)) * 100:.0f}%) at ({c.get("robot_x")}, {c.get("robot_y")}) '
        f'time={c.get("timestamp_iso")} near={c.get("waypoint_name") or "transit"}'
        for c in captures[:40]
    ]
    ev_lines = [
        f'- [+{e.get("elapsed_s")}s] {e.get("event_type")}: {e.get("message")}'
        for e in events[:50]
    ]

    return (
        'You are a U.S. Army Unmanned Ground Vehicle (UGV) Operations Officer writing '
        'a formal After Action Report (AAR) aligned with TC 25-20 and FM 7-0.\n'
        'Analyze ONLY the verified mission telemetry below. Do NOT invent coordinates, '
        'detections, timestamps, or events.\n\n'
        f'UNIT: {mission_data.get("unit_designation")}\n'
        f'MISSION: {mission_data.get("mission_name")} (ID: {mission_data.get("mission_id")})\n'
        f'AREA OF OPERATIONS: {mission_data.get("area_of_operations")}\n'
        f'FINAL PHASE: {mission_data.get("phase")}\n'
        f'DURATION: {mission_data.get("duration_s")} seconds\n'
        f'WAYPOINT SUMMARY: {json.dumps(counts)}\n\n'
        'WAYPOINTS:\n'
        + ('\n'.join(wp_lines) if wp_lines else '- None')
        + '\n\nISR CAPTURES (HUMANS & ITEMS OF INTEREST):\n'
        + ('\n'.join(cap_lines) if cap_lines else '- None')
        + '\n\nKEY EVENT LOG:\n'
        + ('\n'.join(ev_lines) if ev_lines else '- None')
        + '\n\nReturn ONLY a valid JSON object (no markdown outside JSON) with these exact keys:\n'
        '{\n'
        '  "bluf": "2-3 sentence Bottom Line Up Front executive summary in formal military style.",\n'
        '  "mission_assessment": "2-4 sentence tactical assessment of navigation performance, '
        'obstacle/timeout friction, and ISR coverage.",\n'
        '  "sustains": ["3 to 5 concise bullet strings describing what went well."],\n'
        '  "improves": ["3 to 5 concise bullet strings describing friction points, skipped/stuck '
        'waypoints, or sensor/planning gaps."],\n'
        '  "recommendations": [\n'
        '    {"issue": "short issue", "recommendation": "concrete corrective action", '
        '"owner": "UGV Operator / Autonomy / ISR", "priority": "HIGH|MEDIUM|LOW"}\n'
        '  ]\n'
        '}\n'
    )


def query_ollama_analysis(
    mission_data: dict[str, Any],
    ollama_url: str = 'http://localhost:11434',
    model: str = 'qwen3.5:4b',
    timeout_s: float = 180.0,
) -> dict[str, Any] | None:
    """Call local Ollama /api/generate and parse structured AAR analysis JSON."""
    prompt = _build_llm_prompt(mission_data)
    body = json.dumps(
        {
            'model': model,
            'prompt': prompt,
            'stream': False,
            'think': False,
            'options': {'temperature': 0.2, 'num_predict': 1200},
        }
    ).encode('utf-8')
    url = ollama_url.rstrip('/') + '/api/generate'
    req = urllib.request.Request(
        url,
        data=body,
        headers={'Content-Type': 'application/json'},
        method='POST',
    )
    try:
        with urllib.request.urlopen(req, timeout=timeout_s) as resp:
            payload = json.loads(resp.read().decode('utf-8'))
        raw_text = str(payload.get('response') or '')
        parsed = _extract_json_object(raw_text)
        if parsed is not None:
            return parsed
        # If model returned plain prose instead of JSON, still preserve it as BLUF
        cleaned = _strip_think_tags(raw_text)
        if cleaned:
            return {'bluf': cleaned}
        return None
    except (urllib.error.URLError, TimeoutError, json.JSONDecodeError, OSError):
        return None


def _deterministic_analysis(mission_data: dict[str, Any]) -> dict[str, Any]:
    """Build an accurate doctrinal fallback analysis when Ollama is unavailable."""
    counts = mission_data.get('waypoint_counts') or {}
    total = int(counts.get('total', 0))
    reached = int(counts.get('reached', 0))
    skipped_to = int(counts.get('skipped_timeout', 0))
    skipped_st = int(counts.get('skipped_stuck', 0))
    skipped_man = int(counts.get('skipped_manual', 0))
    skipped = skipped_to + skipped_st + skipped_man

    captures = mission_data.get('captures') or []
    humans = [c for c in captures if c.get('category') == 'human']
    items = [c for c in captures if c.get('category') == 'item']
    duration = float(mission_data.get('duration_s', 0.0))
    phase = str(mission_data.get('phase', 'COMPLETED'))

    bluf = (
        f'During operation {mission_data.get("mission_name", "Recon Mission")} '
        f'({duration:.0f}s, status: {phase}), the UGV reached {reached} of {total} '
        f'planned waypoints ({skipped} skipped) and recorded {len(humans)} human sighting(s) '
        f'and {len(items)} item-of-interest capture(s).'
    )

    assessment = (
        f'Autonomous waypoint execution achieved a '
        f'{(100.0 * reached / total) if total > 0 else 0.0:.0f}% waypoint completion rate. '
        f'Timeout/stuck recovery logic triggered {skipped_to} timeout skip(s) and '
        f'{skipped_st} stuck skip(s), preventing mission deadlock and preserving asset tempo. '
        f'Onboard ISR perception logged {len(captures)} geotagged photographic capture(s).'
    )

    sustains: list[str] = []
    if reached > 0:
        sustains.append(
            f'Successful autonomous navigation to {reached}/{total} assigned waypoints on SLAM map.'
        )
    if captures:
        sustains.append(
            f'Automated ISR pipeline captured {len(humans)} human and {len(items)} item-of-interest '
            'images with synchronized map coordinates and timestamps.'
        )
    if skipped > 0:
        sustains.append(
            'Smart waypoint give-up logic prevented indefinite stall by cancelling unreachable '
            'goals and advancing the mission queue.'
        )
    sustains.append(
        'Continuous event logging captured full chronological telemetry for post-mission review.'
    )

    improves: list[str] = []
    if skipped_st > 0:
        improves.append(
            f'{skipped_st} waypoint(s) were skipped due to stuck/no-progress conditions; inspect '
            'local costmap inflation and obstacle clearance around those coordinates.'
        )
    if skipped_to > 0:
        improves.append(
            f'{skipped_to} waypoint(s) exceeded their allocated travel timeout; review waypoint '
            'spacing or increase per-waypoint time allowance.'
        )
    if not captures:
        improves.append(
            'No human or item-of-interest detections were logged; verify camera FOV, lighting, '
            'and YOLO model availability before next sortie.'
        )
    if not improves:
        improves.append(
            'Verify map loop-closure accuracy and waypoint standoff margins before operating '
            'in denser obstacle environments.'
        )

    recommendations = [
        {
            'issue': 'Unreachable / slow waypoints'
            if skipped > 0
            else 'Route optimization',
            'recommendation': (
                'Review skipped waypoint coordinates on Annex A map and adjust Nav2 costmap '
                'inflation or waypoint placement away from narrow pinch points.'
                if skipped > 0
                else 'Maintain current waypoint spacing and verify recovery timeout thresholds.'
            ),
            'owner': 'Autonomy / UGV Operator',
            'priority': 'HIGH' if skipped > 0 else 'LOW',
        },
        {
            'issue': 'ISR verification',
            'recommendation': (
                'Review Annex B photographic captures to confirm positive identification '
                'and refine items-of-interest list if false positives occurred.'
            ),
            'owner': 'ISR Analyst',
            'priority': 'MEDIUM',
        },
    ]
    return {
        'bluf': bluf,
        'mission_assessment': assessment,
        'sustains': sustains,
        'improves': improves,
        'recommendations': recommendations,
    }


def _render_markdown(
    mission_data: dict[str, Any],
    analysis: dict[str, Any],
    model_label: str,
    model_note: str,
    mission_dir: Path,
    min_capture_confidence: float = 0.75,
) -> str:
    """Assemble the complete formal US military AAR Markdown document."""
    classification = str(
        mission_data.get('classification_banner')
        or 'UNCLASSIFIED // FOR TRAINING / EXERCISE USE'
    )
    unit = str(mission_data.get('unit_designation') or 'PERSEUS-LITE UGV RECON ELEMENT')
    mission_id = str(mission_data.get('mission_id') or 'MISSION')
    mission_name = str(mission_data.get('mission_name') or 'Recon Mission')
    ao = str(mission_data.get('area_of_operations') or 'LOCAL TEST RANGE')
    start_iso = str(mission_data.get('started_at_iso') or '')
    end_iso = str(mission_data.get('ended_at_iso') or '')
    dtg_start = format_military_dtg(start_iso)
    dtg_end = format_military_dtg(end_iso)
    duration_s = float(mission_data.get('duration_s', 0.0))
    phase = str(mission_data.get('phase', 'COMPLETED'))
    counts = mission_data.get('waypoint_counts') or {}
    waypoints = mission_data.get('waypoints') or []
    captures = mission_data.get('captures') or []
    events = mission_data.get('events') or []

    humans = [c for c in captures if c.get('category') == 'human']
    items = [c for c in captures if c.get('category') == 'item']

    fallback = _deterministic_analysis(mission_data)
    bluf = str(analysis.get('bluf') or fallback['bluf']).strip()
    assessment = str(
        analysis.get('mission_assessment') or fallback['mission_assessment']
    ).strip()
    sustains = analysis.get('sustains') or fallback['sustains']
    improves = analysis.get('improves') or fallback['improves']
    recommendations = analysis.get('recommendations') or fallback['recommendations']

    lines: list[str] = [
        f'# AFTER ACTION REPORT (AAR) — {mission_name.upper()}',
        '',
        f'**CLASSIFICATION:** {classification}',
        '',
        '| Field | Value |',
        '| --- | --- |',
        f'| **Unit / Asset** | {unit} |',
        f'| **Mission ID** | {mission_id} |',
        f'| **Area of Operations** | {ao} |',
        f'| **DTG Start / End** | {dtg_start} / {dtg_end} ({duration_s:.1f}s) |',
        f'| **Final Status** | {phase} |',
        f'| **Waypoints Reached** | {counts.get("reached", 0)} / {counts.get("total", 0)} '
        f'(Timeout: {counts.get("skipped_timeout", 0)}, Stuck: {counts.get("skipped_stuck", 0)}) |',
        f'| **ISR Captures** | {len(humans)} Human(s), {len(items)} Item(s) of Interest '
        f'(>= {min_capture_confidence * 100:.0f}% conf) |',
        f'| **AAR Analyst Engine** | {model_label} |',
        '',
    ]
    if model_note:
        lines.extend([f'*Note: {model_note}*', ''])

    lines.extend(
        [
            '## 1. EXECUTIVE SUMMARY (BLUF)',
            '',
            bluf,
            '',
            '## 2. MISSION STATEMENT & TACTICAL ASSESSMENT',
            '',
            f'{unit} conducted an autonomous reconnaissance and waypoint navigation sortie '
            f'across {ao} utilizing SLAM mapping, Nav2 autonomous waypoint following with '
            'timeout/stuck bypass logic, and onboard computer vision ISR capture.',
            '',
            assessment,
            '',
            '## 3. EXECUTION SUMMARY & WAYPOINT MATRIX',
            '',
            '| # | Waypoint | Map Coords (X, Y) | Outcome | Attempts | Duration | Notes |',
            '| --- | --- | --- | --- | --- | --- | --- |',
        ]
    )

    if waypoints:
        for idx, wp in enumerate(waypoints, start=1):
            lines.append(
                f'| {idx} | {wp.get("name")} | '
                f'({float(wp.get("x", 0)):.2f}, {float(wp.get("y", 0)):.2f}) | '
                f'{wp.get("status")} | {wp.get("attempts", 0)} | '
                f'{float(wp.get("duration_s", 0)):.1f}s | {wp.get("reason") or "-"} |'
            )
    else:
        lines.append('| - | None | - | - | 0 | 0.0s | No waypoints planned |')

    lines.extend(
        [
            '',
            '### 3.1 Chronological Key Events Log',
            '',
            '| Seq | DTG | Elapsed | Event | Details |',
            '| --- | --- | --- | --- | --- |',
        ]
    )
    if events:
        for ev in events[:60]:
            msg = str(ev.get('message', '')).replace('|', '/')
            lines.append(
                f'| {ev.get("seq")} | {format_military_dtg(ev.get("timestamp_iso"))} | '
                f'+{float(ev.get("elapsed_s", 0)):.1f}s | {ev.get("event_type")} | {msg} |'
            )
    else:
        lines.append('| - | - | - | NONE | No events recorded |')

    lines.extend(
        [
            '',
            '## 4. INTELLIGENCE, SURVEILLANCE & RECONNAISSANCE (ISR) FINDINGS',
            '',
            '### 4.1 Personnel / Human Sightings',
            '',
            '| ID | DTG | Map Coords (X, Y) | Confidence | Active WP | Image File |',
            '| --- | --- | --- | --- | --- | --- |',
        ]
    )
    if humans:
        for cap in humans:
            lines.append(
                f'| H-{cap.get("capture_id")} | {format_military_dtg(cap.get("timestamp_iso"))} | '
                f'({float(cap.get("robot_x", 0)):.2f}, {float(cap.get("robot_y", 0)):.2f}) | '
                f'{float(cap.get("confidence", 0)) * 100:.0f}% | '
                f'{cap.get("waypoint_name") or "Transit"} | {cap.get("image_relpath")} |'
            )
    else:
        lines.append('| - | - | - | - | - | No personnel detected |')

    lines.extend(
        [
            '',
            '### 4.2 Items of Interest (YOLO Detections)',
            '',
            '| ID | Class | DTG | Map Coords (X, Y) | Confidence | Image File |',
            '| --- | --- | --- | --- | --- | --- |',
        ]
    )
    if items:
        for cap in items:
            lines.append(
                f'| I-{cap.get("capture_id")} | {str(cap.get("label", "")).upper()} | '
                f'{format_military_dtg(cap.get("timestamp_iso"))} | '
                f'({float(cap.get("robot_x", 0)):.2f}, {float(cap.get("robot_y", 0)):.2f}) | '
                f'{float(cap.get("confidence", 0)) * 100:.0f}% | {cap.get("image_relpath")} |'
            )
    else:
        lines.append('| - | - | - | - | - | No items of interest detected |')

    lines.extend(['', '## 5. SUSTAIN (WHAT WENT WELL)', ''])
    for item in sustains:
        lines.append(f'- {str(item).strip()}')

    lines.extend(['', '## 6. IMPROVE (AREAS FOR IMPROVEMENT / FRICTION POINTS)', ''])
    for item in improves:
        lines.append(f'- {str(item).strip()}')

    lines.extend(
        [
            '',
            '## 7. RECOMMENDATIONS & ACTION PLAN',
            '',
            '| Issue | Recommendation | Responsible Element | Priority |',
            '| --- | --- | --- | --- |',
        ]
    )
    for rec in recommendations:
        if isinstance(rec, dict):
            lines.append(
                f'| {str(rec.get("issue", "-")).replace("|", "/")} | '
                f'{str(rec.get("recommendation", "-")).replace("|", "/")} | '
                f'{str(rec.get("owner", "UGV Operator")).replace("|", "/")} | '
                f'{str(rec.get("priority", "MEDIUM")).upper()} |'
            )
        else:
            lines.append(
                f'| Action | {str(rec).replace("|", "/")} | UGV Operator | MEDIUM |'
            )

    if (mission_dir / 'map_snapshot.jpg').is_file():
        lines.extend(
            [
                '',
                '## ANNEX A: AREA OF OPERATIONS MAP & TRACK OVERLAY',
                '',
                '![Area of Operations Map Snapshot](map_snapshot.jpg)',
                '',
            ]
        )

    if captures:
        lines.extend(['', '## ANNEX B: PHOTOGRAPHIC EVIDENCE LOG', ''])
        for cap in captures:
            rel = str(cap.get('image_relpath') or '')
            if rel:
                lines.append(
                    f'### Capture #{cap.get("capture_id")} — '
                    f'{str(cap.get("label", "")).upper()} '
                    f'({float(cap.get("confidence", 0)) * 100:.0f}%) '
                    f'at ({float(cap.get("robot_x", 0)):.2f}, {float(cap.get("robot_y", 0)):.2f}) '
                    f'[{format_military_dtg(cap.get("timestamp_iso"))}]'
                )
                lines.append('')
                lines.append(f'![Capture {cap.get("capture_id")}]({rel})')
                lines.append('')

    lines.extend(['---', f'**{classification}**', ''])
    return '\n'.join(lines)


def generate_after_action_report(
    mission_dir: str | Path,
    mission_data: dict[str, Any] | None = None,
    ollama_url: str = 'http://localhost:11434',
    preferred_model: str = 'qwen3.5:4b',
    timeout_s: float = 180.0,
    min_capture_confidence: float = 0.75,
) -> AarResult:
    """Generate both Markdown (.md) and PDF (.pdf) US military AAR files."""
    mdir = Path(mission_dir).expanduser()
    mdir.mkdir(parents=True, exist_ok=True)

    if mission_data is None:
        log_path = mdir / 'mission_log.json'
        if not log_path.is_file():
            raise FileNotFoundError(f'mission_log.json not found in {mdir}')
        mission_data = json.loads(log_path.read_text(encoding='utf-8'))

    # Filter ISR captures and detection events to only include >= min_conf sightings
    min_conf = max(0.0, min(1.0, float(min_capture_confidence)))
    filtered_data = dict(mission_data)
    filtered_data['captures'] = [
        c
        for c in (mission_data.get('captures') or [])
        if float(c.get('confidence', 0.0)) >= min_conf
    ]
    filtered_data['events'] = [
        e
        for e in (mission_data.get('events') or [])
        if e.get('event_type') not in {'ITEM_DETECTED', 'HUMAN_DETECTED'}
        or float((e.get('details') or {}).get('confidence', 1.0)) >= min_conf
    ]

    mission_id = str(filtered_data.get('mission_id') or mdir.name)
    chosen_model, _avail, note = resolve_ollama_model(ollama_url, preferred_model)

    analysis: dict[str, Any] | None = None
    llm_used = False
    if chosen_model is not None:
        analysis = query_ollama_analysis(
            filtered_data,
            ollama_url=ollama_url,
            model=chosen_model,
            timeout_s=timeout_s,
        )
        if analysis is not None:
            llm_used = True
        else:
            note = (
                f'Ollama request to "{chosen_model}" failed or timed out; '
                'used deterministic doctrinal template fallback.'
            )

    if analysis is None:
        analysis = _deterministic_analysis(filtered_data)
        model_label = 'Deterministic Doctrinal Fallback (Ollama offline)'
    else:
        model_label = f'Local LLM via Ollama ({chosen_model})'

    md_text = _render_markdown(
        mission_data=filtered_data,
        analysis=analysis,
        model_label=model_label,
        model_note=note,
        mission_dir=mdir,
        min_capture_confidence=min_conf,
    )

    md_path = mdir / f'AAR_{mission_id}.md'
    pdf_path = mdir / f'AAR_{mission_id}.pdf'
    md_path.write_text(md_text, encoding='utf-8')
    render_aar_pdf(md_text, filtered_data, mdir, pdf_path)

    return AarResult(
        md_path=md_path,
        pdf_path=pdf_path,
        model_used=chosen_model or 'fallback',
        llm_used=llm_used,
        note=note,
    )


def main(argv: list[str] | None = None) -> int:
    """CLI entry point to regenerate an AAR from any saved mission directory."""
    parser = argparse.ArgumentParser(
        description='Generate a formal US military AAR (.md + .pdf) from a mission directory.'
    )
    parser.add_argument('mission_dir', help='Path to ~/perseus_missions/<mission_id>')
    parser.add_argument(
        '--ollama-url',
        default='http://localhost:11434',
        help='Local Ollama server URL',
    )
    parser.add_argument(
        '--model',
        default='qwen3.5:4b',
        help='Preferred Ollama model tag (default: qwen3.5:4b)',
    )
    parser.add_argument(
        '--timeout',
        type=float,
        default=180.0,
        help='Ollama generation timeout in seconds',
    )
    parser.add_argument(
        '--min-confidence',
        type=float,
        default=0.75,
        help='Minimum capture confidence (0.0-1.0) to include in the AAR (default: 0.75)',
    )
    args = parser.parse_args(argv)
    result = generate_after_action_report(
        mission_dir=args.mission_dir,
        ollama_url=args.ollama_url,
        preferred_model=args.model,
        timeout_s=args.timeout,
        min_capture_confidence=args.min_confidence,
    )
    print(f'AAR Markdown: {result.md_path}')
    print(f'AAR PDF:      {result.pdf_path}')
    print(f'Model used:   {result.model_used} (llm={result.llm_used})')
    if result.note:
        print(f'Note:         {result.note}')
    return 0


if __name__ == '__main__':
    raise SystemExit(main())
