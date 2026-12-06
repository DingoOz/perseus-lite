"""Self-contained pure-Python PDF 1.4 generator for US military After Action Reports.

Zero external PDF dependencies: uses standard Type1 Helvetica/Courier fonts and
native JPEG (/DCTDecode) image XObjects so it works identically on linux-64 and
Jetson linux-aarch64.
"""

from __future__ import annotations

from dataclasses import dataclass
from io import BytesIO
from pathlib import Path
import re
import textwrap
from typing import Any

from PIL import Image

PAGE_W = 612.0  # US Letter width (8.5 in * 72 pt)
PAGE_H = 792.0  # US Letter height (11 in * 72 pt)
MARGIN_X = 46.0
MARGIN_TOP = 54.0
MARGIN_BOTTOM = 50.0
CONTENT_W = PAGE_W - 2.0 * MARGIN_X


def _pdf_escape(text: str) -> str:
    """Escape text for a PDF literal string in WinAnsiEncoding."""
    # Replace non-latin1 glyphs with ASCII equivalents to avoid broken PDF glyphs
    replacements = {
        '\u2014': '--',
        '\u2013': '-',
        '\u2018': "'",
        '\u2019': "'",
        '\u201c': '"',
        '\u201d': '"',
        '\u2022': '*',
        '\u2192': '->',
        '\u00b0': ' deg',
    }
    for src, dst in replacements.items():
        text = text.replace(src, dst)
    safe = text.encode('latin-1', errors='replace').decode('latin-1')
    return safe.replace('\\', '\\\\').replace('(', '\\(').replace(')', '\\)')


def _strip_md_inline(text: str) -> str:
    """Remove basic inline Markdown markers (**bold**, `code`, [text](url))."""
    text = re.sub(r'\[([^\]]+)\]\([^)]+\)', r'\1', text)
    text = re.sub(r'\*\*([^*]+)\*\*', r'\1', text)
    text = re.sub(r'__([^_]+)__', r'\1', text)
    text = re.sub(r'`([^`]+)`', r'\1', text)
    return text.strip()


def _load_jpeg_bytes(
    image_path: Path, max_px: int = 1200
) -> tuple[bytes, int, int] | None:
    """Load an image file and re-encode as baseline RGB JPEG for PDF embedding."""
    if not image_path.is_file():
        return None
    try:
        with Image.open(image_path) as img:
            rgb = img.convert('RGB')
            w, h = rgb.size
            if max(w, h) > max_px:
                scale = max_px / float(max(w, h))
                rgb = rgb.resize(
                    (max(1, int(round(w * scale))), max(1, int(round(h * scale)))),
                    Image.Resampling.LANCZOS,
                )
            w, h = rgb.size
            buf = BytesIO()
            rgb.save(buf, format='JPEG', quality=84, progressive=False, optimize=False)
            return buf.getvalue(), w, h
    except Exception:  # noqa: BLE001
        return None


@dataclass
class _EmbeddedImage:
    name: str
    jpeg_bytes: bytes
    width: int
    height: int
    obj_id: int = 0


class _MilitaryPdfBuilder:
    """Minimal multi-page PDF 1.4 layout engine with banners, tables, and JPEGs."""

    def __init__(self, classification: str, footer_title: str) -> None:
        self.classification = classification or 'UNCLASSIFIED'
        self.footer_title = footer_title or 'AFTER ACTION REPORT'
        self.pages: list[list[str]] = []
        self.images: list[_EmbeddedImage] = []
        self._page_images: list[list[str]] = []
        self._y: float = PAGE_H - MARGIN_TOP
        self._new_page()

    def _new_page(self) -> None:
        self.pages.append([])
        self._page_images.append([])
        self._y = PAGE_H - MARGIN_TOP

    @property
    def _ops(self) -> list[str]:
        return self.pages[-1]

    def _ensure_space(self, needed_pt: float) -> None:
        if self._y - needed_pt < MARGIN_BOTTOM:
            self._new_page()

    def _draw_text(
        self,
        x: float,
        y: float,
        text: str,
        font: str = 'F1',
        size: float = 9.5,
        rgb: tuple[float, float, float] = (0.10, 0.13, 0.17),
    ) -> None:
        r, g, b = rgb
        self._ops.append(
            f'BT /{font} {size:.1f} Tf {r:.3f} {g:.3f} {b:.3f} rg '
            f'{x:.2f} {y:.2f} Td ({_pdf_escape(text)}) Tj ET'
        )

    def _draw_rect(
        self,
        x: float,
        y: float,
        w: float,
        h: float,
        fill_rgb: tuple[float, float, float] | None = None,
        stroke_rgb: tuple[float, float, float] | None = None,
        line_width: float = 0.6,
    ) -> None:
        parts = ['q']
        if fill_rgb is not None:
            parts.append(f'{fill_rgb[0]:.3f} {fill_rgb[1]:.3f} {fill_rgb[2]:.3f} rg')
        if stroke_rgb is not None:
            parts.append(
                f'{line_width:.2f} w {stroke_rgb[0]:.3f} {stroke_rgb[1]:.3f} {stroke_rgb[2]:.3f} RG'
            )
        parts.append(f'{x:.2f} {y:.2f} {w:.2f} {h:.2f} re')
        if fill_rgb is not None and stroke_rgb is not None:
            parts.append('B')
        elif fill_rgb is not None:
            parts.append('f')
        else:
            parts.append('S')
        parts.append('Q')
        self._ops.append(' '.join(parts))

    def _draw_line(
        self,
        x1: float,
        y1: float,
        x2: float,
        y2: float,
        rgb: tuple[float, float, float] = (0.20, 0.28, 0.36),
        width: float = 0.8,
    ) -> None:
        self._ops.append(
            f'q {width:.2f} w {rgb[0]:.3f} {rgb[1]:.3f} {rgb[2]:.3f} RG '
            f'{x1:.2f} {y1:.2f} m {x2:.2f} {y2:.2f} l S Q'
        )

    def add_title_block(self, title: str, subtitle: str) -> None:
        """Render formal military document header banner."""
        self._ensure_space(56)
        self._draw_rect(
            MARGIN_X,
            self._y - 44,
            CONTENT_W,
            44,
            fill_rgb=(0.11, 0.16, 0.22),
        )
        self._draw_text(
            MARGIN_X + 12,
            self._y - 19,
            title.upper(),
            font='F2',
            size=14.0,
            rgb=(0.96, 0.98, 1.0),
        )
        self._draw_text(
            MARGIN_X + 12,
            self._y - 35,
            subtitle,
            font='F1',
            size=9.2,
            rgb=(0.76, 0.84, 0.92),
        )
        self._y -= 54

    def add_heading(self, text: str, level: int = 2) -> None:
        """Render a section heading."""
        clean = _strip_md_inline(text)
        if level <= 2:
            self._ensure_space(34)
            self._y -= 6
            self._draw_rect(
                MARGIN_X,
                self._y - 18,
                CONTENT_W,
                19,
                fill_rgb=(0.90, 0.93, 0.96),
                stroke_rgb=(0.74, 0.80, 0.86),
                line_width=0.5,
            )
            self._draw_text(
                MARGIN_X + 7,
                self._y - 13,
                clean.upper(),
                font='F2',
                size=10.2,
                rgb=(0.09, 0.15, 0.22),
            )
            self._y -= 25
        else:
            self._ensure_space(22)
            self._y -= 4
            self._draw_text(
                MARGIN_X,
                self._y - 11,
                clean,
                font='F2',
                size=9.8,
                rgb=(0.14, 0.22, 0.30),
            )
            self._draw_line(
                MARGIN_X,
                self._y - 14,
                MARGIN_X + CONTENT_W,
                self._y - 14,
                rgb=(0.78, 0.82, 0.86),
                width=0.5,
            )
            self._y -= 20

    def add_paragraph(self, text: str, indent: float = 0.0, bold: bool = False) -> None:
        """Render word-wrapped paragraph text."""
        clean = _strip_md_inline(text)
        if not clean:
            return
        avail_w = CONTENT_W - indent
        max_chars = max(24, int(avail_w / 5.05))
        lines = textwrap.wrap(clean, width=max_chars) or [clean]
        font = 'F2' if bold else 'F1'
        for line in lines:
            self._ensure_space(13.5)
            self._draw_text(MARGIN_X + indent, self._y - 10, line, font=font, size=9.2)
            self._y -= 13.0
        self._y -= 3.5

    def add_bullet(self, text: str) -> None:
        """Render a bulleted list item."""
        clean = _strip_md_inline(text)
        if not clean:
            return
        max_chars = max(24, int((CONTENT_W - 16.0) / 5.05))
        lines = textwrap.wrap(clean, width=max_chars) or [clean]
        for idx, line in enumerate(lines):
            self._ensure_space(13.0)
            if idx == 0:
                self._draw_text(MARGIN_X + 5, self._y - 10, '-', font='F2', size=9.2)
            self._draw_text(MARGIN_X + 15, self._y - 10, line, font='F1', size=9.1)
            self._y -= 12.6
        self._y -= 2.0

    def add_table(self, headers: list[str], rows: list[list[str]]) -> None:
        """Render a bordered table with shaded header row."""
        if not headers:
            return
        ncols = len(headers)
        col_w = CONTENT_W / float(ncols)
        max_chars = max(8, int((col_w - 8.0) / 4.7))

        def draw_row(cells: list[str], is_header: bool) -> None:
            wrapped = [
                textwrap.wrap(_strip_md_inline(c), width=max_chars) or ['']
                for c in (cells + [''] * ncols)[:ncols]
            ]
            nlines = max(1, max(len(w) for w in wrapped))
            row_h = nlines * 11.2 + 6.0
            self._ensure_space(row_h + 2)
            fill = (0.16, 0.22, 0.29) if is_header else (0.98, 0.99, 1.0)
            txt_rgb = (0.98, 0.99, 1.0) if is_header else (0.12, 0.15, 0.19)
            font = 'F2' if is_header else 'F1'

            self._draw_rect(
                MARGIN_X,
                self._y - row_h,
                CONTENT_W,
                row_h,
                fill_rgb=fill,
                stroke_rgb=(0.75, 0.80, 0.85),
                line_width=0.4,
            )
            for c_idx, cell_lines in enumerate(wrapped):
                cx = MARGIN_X + c_idx * col_w
                if c_idx > 0:
                    self._draw_line(
                        cx,
                        self._y,
                        cx,
                        self._y - row_h,
                        rgb=(0.75, 0.80, 0.85),
                        width=0.4,
                    )
                for l_idx, line in enumerate(cell_lines):
                    ty = self._y - 11.5 - l_idx * 11.0
                    self._draw_text(cx + 4, ty, line, font=font, size=8.2, rgb=txt_rgb)
            self._y -= row_h

        draw_row(headers, is_header=True)
        for row in rows:
            draw_row(row, is_header=False)
        self._y -= 8.0

    def _register_image(
        self, image_path: Path, max_px: int = 1200
    ) -> _EmbeddedImage | None:
        loaded = _load_jpeg_bytes(image_path, max_px=max_px)
        if loaded is None:
            return None
        jpeg_bytes, w, h = loaded
        name = f'Im{len(self.images) + 1}'
        img = _EmbeddedImage(name=name, jpeg_bytes=jpeg_bytes, width=w, height=h)
        self.images.append(img)
        return img

    def add_full_width_image(
        self, image_path: Path, caption: str, max_height_pt: float = 310.0
    ) -> None:
        """Embed a centered JPEG image (e.g. AO map snapshot) with caption."""
        img = self._register_image(image_path, max_px=1200)
        if img is None:
            self.add_paragraph(f'[Image unavailable: {image_path.name}]')
            return
        aspect = img.height / float(max(1, img.width))
        draw_w = CONTENT_W
        draw_h = draw_w * aspect
        if draw_h > max_height_pt:
            draw_h = max_height_pt
            draw_w = draw_h / max(1e-3, aspect)
        self._ensure_space(draw_h + 26)
        x = MARGIN_X + (CONTENT_W - draw_w) * 0.5
        y = self._y - draw_h
        self._page_images[-1].append(img.name)
        self._ops.append(
            f'q {draw_w:.2f} 0 0 {draw_h:.2f} {x:.2f} {y:.2f} cm /{img.name} Do Q'
        )
        self._draw_rect(
            x, y, draw_w, draw_h, stroke_rgb=(0.65, 0.70, 0.76), line_width=0.5
        )
        self._y = y - 14
        self._draw_text(
            MARGIN_X,
            self._y,
            caption,
            font='F3',
            size=8.0,
            rgb=(0.30, 0.36, 0.42),
        )
        self._y -= 12

    def add_image_grid(self, items: list[tuple[Path, str]]) -> None:
        """Embed a 2-column photographic evidence grid with captions."""
        if not items:
            self.add_paragraph('No photographic evidence captured during this mission.')
            return
        gap = 14.0
        cell_w = (CONTENT_W - gap) * 0.5
        img_h = 152.0
        caption_h = 34.0
        row_h = img_h + caption_h + 10.0

        for row_start in range(0, len(items), 2):
            pair = items[row_start : row_start + 2]
            self._ensure_space(row_h)
            row_top = self._y
            for col_idx, (img_path, caption) in enumerate(pair):
                cx = MARGIN_X + col_idx * (cell_w + gap)
                img = self._register_image(img_path, max_px=720)
                if img is not None:
                    aspect = img.height / float(max(1, img.width))
                    draw_w = cell_w
                    draw_h = draw_w * aspect
                    if draw_h > img_h:
                        draw_h = img_h
                        draw_w = draw_h / max(1e-3, aspect)
                    ix = cx + (cell_w - draw_w) * 0.5
                    it = row_top - draw_h
                    self._page_images[-1].append(img.name)
                    self._ops.append(
                        f'q {draw_w:.2f} 0 0 {draw_h:.2f} {ix:.2f} {it:.2f} cm /{img.name} Do Q'
                    )
                    self._draw_rect(
                        ix,
                        it,
                        draw_w,
                        draw_h,
                        stroke_rgb=(0.70, 0.75, 0.80),
                        line_width=0.5,
                    )
                cap_lines = textwrap.wrap(caption, width=42)[:3]
                for l_idx, line in enumerate(cap_lines):
                    self._draw_text(
                        cx,
                        row_top - img_h - 11.0 - l_idx * 10.0,
                        line,
                        font='F3',
                        size=7.6,
                        rgb=(0.22, 0.27, 0.33),
                    )
            self._y = row_top - row_h

    def _add_headers_and_footers(self) -> None:
        total_pages = len(self.pages)
        banner_w_est = len(self.classification) * 4.8
        banner_x = max(MARGIN_X, (PAGE_W - banner_w_est) * 0.5)
        for idx, ops in enumerate(self.pages, start=1):
            # Top classification banner
            ops.append(
                f'BT /F2 8.5 Tf 0.550 0.120 0.120 rg '
                f'{banner_x:.2f} {PAGE_H - 26:.2f} Td '
                f'({_pdf_escape(self.classification)}) Tj ET'
            )
            # Bottom divider + footer + classification
            ops.append(
                f'q 0.50 w 0.720 0.760 0.800 RG {MARGIN_X:.2f} 38.00 m '
                f'{PAGE_W - MARGIN_X:.2f} 38.00 l S Q'
            )
            ops.append(
                f'BT /F1 7.8 Tf 0.350 0.400 0.460 rg {MARGIN_X:.2f} 27.00 Td '
                f'({_pdf_escape(self.footer_title)}) Tj ET'
            )
            page_str = f'Page {idx} of {total_pages}'
            ops.append(
                f'BT /F1 7.8 Tf 0.350 0.400 0.460 rg {PAGE_W - MARGIN_X - 58:.2f} 27.00 Td '
                f'({_pdf_escape(page_str)}) Tj ET'
            )
            ops.append(
                f'BT /F2 8.5 Tf 0.550 0.120 0.120 rg '
                f'{banner_x:.2f} 14.00 Td '
                f'({_pdf_escape(self.classification)}) Tj ET'
            )

    def build_bytes(self) -> bytes:
        """Assemble and return complete PDF 1.4 binary bytes."""
        self._add_headers_and_footers()

        objects: list[bytes] = []

        def add_obj(body: bytes) -> int:
            objects.append(body)
            return len(objects)

        # 1: Catalog (placeholder, updated once Pages id known)
        # 2: Pages (placeholder)
        # 3, 4, 5: Type1 fonts (Helvetica, Helvetica-Bold, Courier)
        catalog_id = add_obj(b'')
        pages_id = add_obj(b'')
        f1_id = add_obj(
            b'<< /Type /Font /Subtype /Type1 /BaseFont /Helvetica /Encoding /WinAnsiEncoding >>'
        )
        f2_id = add_obj(
            b'<< /Type /Font /Subtype /Type1 /BaseFont /Helvetica-Bold /Encoding /WinAnsiEncoding >>'
        )
        f3_id = add_obj(
            b'<< /Type /Font /Subtype /Type1 /BaseFont /Courier /Encoding /WinAnsiEncoding >>'
        )

        # Image XObjects
        img_id_by_name: dict[str, int] = {}
        for img in self.images:
            header = (
                f'<< /Type /XObject /Subtype /Image /Width {img.width} '
                f'/Height {img.height} /ColorSpace /DeviceRGB '
                f'/BitsPerComponent 8 /Filter /DCTDecode '
                f'/Length {len(img.jpeg_bytes)} >>\nstream\n'
            ).encode('ascii')
            img.obj_id = add_obj(header + img.jpeg_bytes + b'\nendstream')
            img_id_by_name[img.name] = img.obj_id

        # Page & content stream objects
        page_ids: list[int] = []
        for ops, img_names in zip(self.pages, self._page_images):
            stream_bytes = '\n'.join(ops).encode('latin-1', errors='replace')
            content_id = add_obj(
                f'<< /Length {len(stream_bytes)} >>\nstream\n'.encode('ascii')
                + stream_bytes
                + b'\nendstream'
            )
            xobj_entries = ' '.join(
                f'/{name} {img_id_by_name[name]} 0 R'
                for name in dict.fromkeys(img_names)
                if name in img_id_by_name
            )
            xobj_dict = f' /XObject << {xobj_entries} >>' if xobj_entries else ''
            page_dict = (
                f'<< /Type /Page /Parent {pages_id} 0 R '
                f'/MediaBox [0 0 {PAGE_W:.0f} {PAGE_H:.0f}] '
                f'/Resources << /Font << /F1 {f1_id} 0 R /F2 {f2_id} 0 R /F3 {f3_id} 0 R >>'
                f'{xobj_dict} >> '
                f'/Contents {content_id} 0 R >>'
            ).encode('ascii')
            page_ids.append(add_obj(page_dict))

        kids_str = ' '.join(f'{pid} 0 R' for pid in page_ids)
        objects[pages_id - 1] = (
            f'<< /Type /Pages /Kids [ {kids_str} ] /Count {len(page_ids)} >>'
        ).encode('ascii')
        objects[catalog_id - 1] = (
            f'<< /Type /Catalog /Pages {pages_id} 0 R >>'
        ).encode('ascii')

        out = bytearray(b'%PDF-1.4\n%\xe2\xe3\xcf\xd3\n')
        offsets: list[int] = [0]
        for idx, body in enumerate(objects, start=1):
            offsets.append(len(out))
            out.extend(f'{idx} 0 obj\n'.encode('ascii'))
            out.extend(body)
            out.extend(b'\nendobj\n')

        xref_pos = len(out)
        out.extend(f'xref\n0 {len(objects) + 1}\n'.encode('ascii'))
        out.extend(b'0000000000 65535 f \n')
        for off in offsets[1:]:
            out.extend(f'{off:010d} 00000 n \n'.encode('ascii'))
        out.extend(
            (
                f'trailer\n<< /Size {len(objects) + 1} /Root {catalog_id} 0 R >>\n'
                f'startxref\n{xref_pos}\n%%EOF\n'
            ).encode('ascii')
        )
        return bytes(out)


def render_aar_pdf(
    markdown_text: str,
    mission_data: dict[str, Any],
    mission_dir: Path,
    output_pdf_path: Path,
) -> Path:
    """Render a military After Action Report Markdown + evidence images to PDF."""
    classification = str(
        mission_data.get('classification_banner')
        or 'UNCLASSIFIED // FOR TRAINING / EXERCISE USE'
    )
    mission_id = str(mission_data.get('mission_id') or 'MISSION')
    unit = str(mission_data.get('unit_designation') or 'PERSEUS-LITE UGV RECON ELEMENT')
    mission_name = str(mission_data.get('mission_name') or 'Recon Mission')

    builder = _MilitaryPdfBuilder(
        classification=classification,
        footer_title=f'AFTER ACTION REPORT (AAR) | {mission_id}',
    )
    builder.add_title_block(
        title='AFTER ACTION REPORT (AAR)',
        subtitle=f'{unit}  |  OP: {mission_name}  |  ID: {mission_id}',
    )

    lines = markdown_text.splitlines()
    idx = 0
    while idx < len(lines):
        raw = lines[idx].strip()
        if not raw or raw == '---':
            idx += 1
            continue
        # Skip image markdown lines (handled cleanly in Annex A & B below)
        if raw.startswith('!['):
            idx += 1
            continue
        if raw.startswith('# '):
            # Top title already drawn in banner
            idx += 1
            continue
        if raw.startswith('## '):
            builder.add_heading(raw[3:].strip(), level=2)
            idx += 1
            continue
        if raw.startswith('### '):
            builder.add_heading(raw[4:].strip(), level=3)
            idx += 1
            continue
        # Markdown table block
        if raw.startswith('|') and raw.endswith('|'):
            table_lines: list[str] = []
            while idx < len(lines) and lines[idx].strip().startswith('|'):
                table_lines.append(lines[idx].strip())
                idx += 1
            parsed_rows = [
                [cell.strip() for cell in row.strip('|').split('|')]
                for row in table_lines
            ]
            if len(parsed_rows) >= 2:
                headers = parsed_rows[0]
                # Skip separator row (|---|---|)
                body = [
                    r
                    for r in parsed_rows[1:]
                    if not all(set(c.replace(' ', '')) <= {'-', ':'} for c in r)
                ]
                builder.add_table(headers, body)
            continue
        if raw.startswith('- ') or raw.startswith('* '):
            builder.add_bullet(raw[2:].strip())
            idx += 1
            continue
        builder.add_paragraph(raw)
        idx += 1

    # Annex A: Area of Operations Map Snapshot
    map_img = mission_dir / 'map_snapshot.jpg'
    if map_img.is_file():
        builder.add_heading('ANNEX A: AREA OF OPERATIONS MAP & TRACK OVERLAY', level=2)
        builder.add_full_width_image(
            map_img,
            caption=f'Figure A-1: SLAM Occupancy Map, Planned Waypoints, Driven Track, and ISR Pins ({mission_id})',
        )

    # Annex B: Photographic Evidence Grid
    captures = mission_data.get('captures') or []
    if captures:
        builder.add_heading('ANNEX B: PHOTOGRAPHIC EVIDENCE LOG', level=2)
        evidence_items: list[tuple[Path, str]] = []
        for cap in captures:
            rel = str(cap.get('image_relpath') or '')
            if not rel:
                continue
            img_path = mission_dir / rel
            if not img_path.is_file():
                continue
            cid = cap.get('capture_id', '?')
            cat = str(cap.get('category', 'item')).upper()
            lbl = str(cap.get('label', 'object')).upper()
            conf = float(cap.get('confidence', 0.0)) * 100.0
            rx = float(cap.get('robot_x', 0.0))
            ry = float(cap.get('robot_y', 0.0))
            ts = str(cap.get('timestamp_iso', ''))
            caption = (
                f'FIG B-{cid}: [{cat}] {lbl} ({conf:.0f}%) | '
                f'POS ({rx:.2f}, {ry:.2f}) | {ts}'
            )
            evidence_items.append((img_path, caption))
        builder.add_image_grid(evidence_items)

    output_pdf_path.parent.mkdir(parents=True, exist_ok=True)
    output_pdf_path.write_bytes(builder.build_bytes())
    return output_pdf_path
