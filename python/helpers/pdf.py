"""Makes a picture of one page of a PDF, for the floor plan wizard. Robo-Sim
runs it with its own Python, which needs pypdfium2 (pip install pypdfium2).

    pdf.py --page N --out PICTURE.png -- FILE.pdf

N counts from 1. It writes the page as a PNG, at most 4096 pixels on a side,
on white. Then it says, as one line of JSON on its output, {"kind": "page",
"file": ..., "page": N, "pages": how many the PDF has, "width": ...,
"height": ...}, and ends. Problems go to its error output, one line each.
"""

import argparse
import json
import struct
import sys
import zlib
from pathlib import Path

# The largest picture made, in pixels on a side: as large as Robo-Sim reads.
LARGEST = 4096
# Pixels per point at most, for small pages: 432 dots per inch.
MOST_SCALE = 6.0


def fail(text):
    """Tells Robo-Sim what went wrong, and ends."""
    print(text, file=sys.stderr, flush=True)
    return 1


def chunk(kind, data):
    """One chunk of a PNG file."""
    body = kind + data
    return struct.pack(">I", len(data)) + body + struct.pack(">I", zlib.crc32(body) & 0xFFFFFFFF)


def png(width, height, channels, pixels):
    """A PNG of pixels, row by row, in grey (1 channel) or RGB (3)."""
    kind = 0 if channels == 1 else 2
    row = width * channels
    rows = b"".join(b"\x00" + pixels[y * row : (y + 1) * row] for y in range(height))
    head = struct.pack(">IIBBBBB", width, height, 8, kind, 0, 0, 0)
    return (
        b"\x89PNG\r\n\x1a\n"
        + chunk(b"IHDR", head)
        + chunk(b"IDAT", zlib.compress(rows, 6))
        + chunk(b"IEND", b"")
    )


def pixels_of(bitmap):
    """The bitmap's pixels as grey or RGB, without padding: (channels, bytes)."""
    width, height = bitmap.width, bitmap.height
    channels = int(getattr(bitmap, "n_channels", 0) or 4)
    stride = int(getattr(bitmap, "stride", 0) or width * channels)
    raw = bytes(bitmap.buffer)
    row = width * channels
    if stride != row:
        raw = b"".join(raw[y * stride : y * stride + row] for y in range(height))
    if channels == 1:
        return 1, raw
    # pdfium gives blue, green, red, unless the byte order was reversed.
    rgb_order = bool(getattr(bitmap, "rev_byteorder", False))
    first, last = (0, 2) if rgb_order else (2, 0)
    out = bytearray(width * height * 3)
    out[0::3] = raw[first::channels]
    out[1::3] = raw[1::channels]
    out[2::3] = raw[last::channels]
    return 3, bytes(out)


def main(argv):
    parser = argparse.ArgumentParser(description="Makes a PNG of a PDF's page.")
    parser.add_argument("file")
    parser.add_argument("--page", type=int, default=1)
    parser.add_argument("--out", required=True)
    args = parser.parse_args(argv)
    try:
        import pypdfium2 as pdfium
    except ImportError:
        return fail("Robo-Sim's Python needs pypdfium2 to read a PDF: install pypdfium2.")
    try:
        pdf = pdfium.PdfDocument(args.file)
    except Exception as e:
        return fail(f"this PDF cannot be read ({e})")
    pages = len(pdf)
    if pages == 0:
        return fail("this PDF has no pages")
    if not 1 <= args.page <= pages:
        return fail(f"this PDF has pages 1 to {pages}, not {args.page}")
    try:
        page = pdf[args.page - 1]
        width, height = page.get_size()
        scale = min(LARGEST / max(width, height, 1.0), MOST_SCALE)
        bitmap = page.render(scale=scale, fill_color=(255, 255, 255, 255))
        channels, pixels = pixels_of(bitmap)
        out = Path(args.out)
        out.parent.mkdir(parents=True, exist_ok=True)
        out.write_bytes(png(bitmap.width, bitmap.height, channels, pixels))
    except Exception as e:
        return fail(f"page {args.page} of this PDF cannot be drawn ({e})")
    head = {
        "kind": "page",
        "file": str(out),
        "page": args.page,
        "pages": pages,
        "width": bitmap.width,
        "height": bitmap.height,
    }
    print(json.dumps(head), flush=True)
    return 0


if __name__ == "__main__":
    sys.exit(main(sys.argv[1:]))
