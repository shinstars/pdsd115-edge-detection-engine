#!/usr/bin/env python3
"""Bit-accurate golden reference model for edge_detection_engine."""

from pathlib import Path
import sys


def rgb_to_gray(r: int, g: int, b: int) -> int:
    return (77 * r + 150 * g + 29 * b) >> 8


def get_window(img: list[list[int]], y: int, x: int, height: int, width: int) -> list[int]:
    vals = []
    for dy in (-1, 0, 1):
        for dx in (-1, 0, 1):
            ny, nx = y + dy, x + dx
            if 0 <= ny < height and 0 <= nx < width:
                vals.append(img[ny][nx])
            else:
                vals.append(0)
    return vals


def apply_filter(gray: list[list[int]], mode: int, height: int = 128, width: int = 128) -> list[list[int]]:
    out = [[0] * width for _ in range(height)]
    for y in range(height):
        for x in range(width):
            w = get_window(gray, y, x, height, width)
            if mode == 0:
                out[y][x] = sum(w) // 9
            else:
                out[y][x] = sorted(w)[4]
    return out


def apply_sobel(filt: list[list[int]], height: int = 128, width: int = 128) -> list[tuple[int, int]]:
    out = []
    for y in range(height):
        for x in range(width):
            w0, w1, w2, w3, w4, w5, w6, w7, w8 = get_window(filt, y, x, height, width)
            gx = -w0 + w2 - 2 * w3 + 2 * w5 - w6 + w8
            gy = -w0 - 2 * w1 - w2 + w6 + 2 * w7 + w8
            ex = 255 if abs(gx) > 128 else 0
            ey = 255 if abs(gy) > 128 else 0
            out.append((ex, ey))
    return out


def load_pat(path: Path, height: int = 128, width: int = 128) -> list[list[int]]:
    tokens = path.read_text().split()
    n = int(tokens[0])
    assert n == height * width, f"Expected {height * width}, got {n}"
    img = [[0] * width for _ in range(height)]
    idx = 1
    for y in range(height):
        for x in range(width):
            r, g, b = int(tokens[idx]), int(tokens[idx + 1]), int(tokens[idx + 2])
            idx += 3
            img[y][x] = rgb_to_gray(r, g, b)
    return img


def load_golden(path: Path, height: int = 128, width: int = 128) -> list[tuple[int, int]]:
    tokens = path.read_text().split()
    n = int(tokens[0])
    assert n == height * width
    out = []
    idx = 1
    for _ in range(n):
        gx, gy = int(tokens[idx]), int(tokens[idx + 1])
        idx += 2
        out.append((255 if gx else 0, 255 if gy else 0))
    return out


def main() -> int:
    sim_dir = Path(__file__).resolve().parent.parent / "edge_detection_engine" / "SIM"
    cases = [
        ("pat1.pat", 0),
        ("pat2.pat", 0),
        ("pat3.pat", 1),
        ("pat4.pat", 1),
    ]
    all_ok = True
    for name, mode in cases:
        gray = load_pat(sim_dir / "pattern" / "pat" / name)
        filt = apply_filter(gray, mode)
        sobel = apply_sobel(filt)
        golden = load_golden(sim_dir / "pattern" / "golden" / name)
        mismatches = sum(1 for a, b in zip(sobel, golden) if a != b)
        status = "PASS" if mismatches == 0 else f"FAIL ({mismatches} mismatches)"
        print(f"{name} (mode={mode}): {status}")
        if mismatches != 0:
            all_ok = False
    return 0 if all_ok else 1


if __name__ == "__main__":
    sys.exit(main())
