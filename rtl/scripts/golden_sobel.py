"""Bit-exact Python/NumPy golden reference model matching rtl/src/sobel_filter_3x3.sv."""

from __future__ import annotations

import argparse
from pathlib import Path
import sys

import numpy as np
from PIL import Image

REPO_ROOT = Path(__file__).resolve().parents[2]
if str(REPO_ROOT / "src") not in sys.path:
    sys.path.insert(0, str(REPO_ROOT / "src"))

TB_DIR = REPO_ROOT / "rtl" / "tb"
BUILD_DIR = REPO_ROOT / "rtl" / "build"

MODE_SOBEL = 0
MODE_GAUSSIAN = 1
MODE_SHARPEN = 2


def rgb_to_gray_rtl(rgb: np.ndarray) -> np.ndarray:
    """Convert RGB uint8 image to RTL-friendly luminance: (R + 2*G + B) >> 2."""
    r = rgb[:, :, 0].astype(np.int32)
    g = rgb[:, :, 1].astype(np.int32)
    b = rgb[:, :, 2].astype(np.int32)
    return ((r + (g << 1) + b) >> 2).astype(np.uint8)


def golden_convolve_3x3(
    gray: np.ndarray,
    mode: int = MODE_SOBEL,
    thresh_en: bool = False,
    thresh_val: int = 60,
) -> np.ndarray:
    """Return exact (H-2, W-2) interior uint8 output matching line_buffer_3x3 + sobel_filter_3x3."""
    if gray.ndim != 2 or gray.shape[0] < 3 or gray.shape[1] < 3:
        raise ValueError("Input grayscale image must be 2D with shape >= (3, 3)")
    img = gray.astype(np.int32)
    p00, p01, p02 = img[:-2, :-2], img[:-2, 1:-1], img[:-2, 2:]
    p10, p11, p12 = img[1:-1, :-2], img[1:-1, 1:-1], img[1:-1, 2:]
    p20, p21, p22 = img[2:, :-2], img[2:, 1:-1], img[2:, 2:]

    if mode == MODE_SOBEL:
        gx = -p00 + p02 - 2 * p10 + 2 * p12 - p20 + p22
        gy = -p00 - 2 * p01 - p02 + p20 + 2 * p21 + p22
        raw = np.clip(np.abs(gx) + np.abs(gy), 0, 255).astype(np.uint8)
    elif mode == MODE_GAUSSIAN:
        gsum = p00 + 2 * p01 + p02 + 2 * p10 + 4 * p11 + 2 * p12 + p20 + 2 * p21 + p22
        raw = (gsum >> 4).astype(np.uint8)
    elif mode == MODE_SHARPEN:
        sharp = 5 * p11 - p01 - p10 - p12 - p21
        raw = np.clip(sharp, 0, 255).astype(np.uint8)
    else:
        raise ValueError(f"Unsupported filter mode: {mode}")

    if thresh_en:
        return np.where(raw >= thresh_val, 255, 0).astype(np.uint8)
    return raw


def write_hex(arr: np.ndarray, path: Path) -> None:
    path.parent.mkdir(parents=True, exist_ok=True)
    flat = arr.reshape(-1)
    with path.open("w", encoding="utf-8", newline="\n") as fh:
        for val in flat:
            fh.write(f"{int(val) & 0xFF:02x}\n")


def read_hex(path: Path, shape: tuple[int, int]) -> np.ndarray:
    vals = [int(line.strip(), 16) for line in path.read_text(encoding="utf-8").splitlines() if line.strip()]
    expected = shape[0] * shape[1]
    if len(vals) != expected:
        raise ValueError(f"Expected {expected} hex entries in {path}, got {len(vals)}")
    return np.asarray(vals, dtype=np.uint8).reshape(shape)


def generate_warehouse_gray_frame(size: int = 32) -> np.ndarray:
    """Capture a real RaycastSimBackend frame showing the red box & pillar and resize cleanly."""
    from edgeagent.sim import Pose2D, RaycastSimBackend

    sim = RaycastSimBackend(initial_pose=Pose2D(-1.2, 0.2, 0.12))
    frame = sim.get_camera_frame()
    pil = Image.fromarray(frame.rgb, mode="RGB").resize((size, size), Image.Resampling.BILINEAR)
    return rgb_to_gray_rtl(np.asarray(pil, dtype=np.uint8))


def generate_all_vectors(tb_dir: Path = TB_DIR, img_size: int = 32, seed: int = 2026) -> dict[str, np.ndarray]:
    """Generate stimulus & expected golden hex vectors for tb_edge_accel.sv."""
    rng = np.random.default_rng(seed)

    warehouse = generate_warehouse_gray_frame(img_size)
    # Checkerboard + diagonal ramp pattern for Gaussian blur check
    yy, xx = np.mgrid[0:img_size, 0:img_size]
    checker = np.where((((xx // 4) + (yy // 4)) & 1) == 0, 210, 40)
    ramp = ((xx * 5 + yy * 3) & 0xFF)
    gauss_img = np.clip((checker + ramp) // 2, 0, 255).astype(np.uint8)
    # Random texture for Laplacian sharpen stress test
    rand_img = rng.integers(0, 256, size=(img_size, img_size), dtype=np.uint8)

    exp_sobel = golden_convolve_3x3(warehouse, mode=MODE_SOBEL, thresh_en=False)
    exp_thresh = golden_convolve_3x3(warehouse, mode=MODE_SOBEL, thresh_en=True, thresh_val=60)
    exp_gauss = golden_convolve_3x3(gauss_img, mode=MODE_GAUSSIAN, thresh_en=False)
    exp_sharp = golden_convolve_3x3(rand_img, mode=MODE_SHARPEN, thresh_en=False)

    write_hex(warehouse, tb_dir / "stimulus_warehouse.hex")
    write_hex(gauss_img, tb_dir / "stimulus_gauss.hex")
    write_hex(rand_img, tb_dir / "stimulus_rand.hex")

    write_hex(exp_sobel, tb_dir / "expected_sobel.hex")
    write_hex(exp_thresh, tb_dir / "expected_thresh.hex")
    write_hex(exp_gauss, tb_dir / "expected_gauss.hex")
    write_hex(exp_sharp, tb_dir / "expected_sharp.hex")

    return {
        "warehouse": warehouse,
        "gauss_img": gauss_img,
        "rand_img": rand_img,
        "exp_sobel": exp_sobel,
        "exp_thresh": exp_thresh,
        "exp_gauss": exp_gauss,
        "exp_sharp": exp_sharp,
    }


def main() -> None:
    parser = argparse.ArgumentParser(description="Generate golden stimulus/expected hex files for RTL verification")
    parser.add_argument("--tb-dir", default=str(TB_DIR))
    parser.add_argument("--img-size", type=int, default=32)
    args = parser.parse_args()
    vecs = generate_all_vectors(tb_dir=Path(args.tb_dir), img_size=args.img_size)
    out_px = vecs["exp_sobel"].size
    print(f"Generated 32x32 golden vectors in {args.tb_dir} ({out_px} expected interior pixels per frame).")


if __name__ == "__main__":
    main()
