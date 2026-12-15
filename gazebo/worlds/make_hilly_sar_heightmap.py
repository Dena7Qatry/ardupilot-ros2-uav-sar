#!/usr/bin/env python3
"""
Generate hilly_sar_heightmap.png for the SAR world.

Layout (100 m x 100 m world, max terrain height 9 m):
  - Flat launch pad at the origin (r < 8 m, height 0 m).
  - Victim clearings flattened at: (12,-10), (-15,8), (6,4)
    and mirrored at (12,10), (-15,-8), (6,-4) so the victims stand on
    flat ground regardless of the heightmap y-axis convention.
  - Rolling hills elsewhere, max ~8 m so a 15 m cruise altitude clears
    the whole area.

Outputs:
  - hilly_sar_heightmap.png (513x513, 8-bit gray)
  - sar_terrain_heights.txt  (heights at key points for the mission node)
"""
import numpy as np
from PIL import Image

WORLD_SIZE = 100.0        # meters (square)
MAX_HEIGHT = 9.0          # meters; maps to pixel value 255
IMG_SIZE = 513            # pixels (~0.195 m per pixel)

# victim clearings (flat patches so recumbent victims rest on the ground):
# victim_1 (12.88, -21.28), victim_2 (-18.23, -0.3), victim_3 (18, 23),
# plus older prop spots kept flat (crash debris, rescue tarp)
VICTIM_SPOTS = [(12.0, -10.0), (-15.0, 8.0), (6.0, 4.0), (12.88, -21.28),
                (20.0, 24.0),   # victim_3: on the wp11->12 lane, 2 m after the turn
                (2.5, -24.0),   # victim_1: beside wp8 turn (lane x=4, south)
                (5.5, 24.0)]    # victim_2: beside wp7 turn (lane x=4, north)
PAD_CENTER = (0.0, 0.0)
PAD_RADIUS = 8.0          # flat launch pad
PAD_FADE = 7.0            # smooth blend zone around the pad
CLEAR_RADIUS = 5.0        # flat clearing radius around each victim
CLEAR_FADE = 4.0

RNG = np.random.default_rng(42)


def world_to_px(x, y):
    """World (x, y) in [-size/2, size/2] -> image pixel (col, row).

    Convention used by gz-sim: image left->right = -x->+x,
    image top->bottom = +y->-y.
    """
    col = (x / WORLD_SIZE + 0.5) * (IMG_SIZE - 1)
    row = (0.5 - y / WORLD_SIZE) * (IMG_SIZE - 1)
    return col, row


def smooth_noise(img_size, scale, amp):
    """Low-pass random noise upsampled to img_size."""
    small = RNG.random((scale, scale))
    im = Image.fromarray((small * 255).astype(np.uint8)).resize(
        (img_size, img_size), Image.BICUBIC)
    return (np.asarray(im, dtype=np.float64) / 255.0 - 0.5) * 2.0 * amp


def build_heightmap():
    xs = np.linspace(-WORLD_SIZE / 2, WORLD_SIZE / 2, IMG_SIZE)
    ys = np.linspace(WORLD_SIZE / 2, -WORLD_SIZE / 2, IMG_SIZE)  # top row = +y
    X, Y = np.meshgrid(xs, ys)

    # ---- rolling hills: sum of gaussian bumps -------------------------
    hills = [
        # (cx, cy, sigma, amplitude)
        (30.0,  25.0, 14.0, 6.5),
        (-30.0, 30.0, 12.0, 5.5),
        (32.0, -30.0, 13.0, 7.0),
        (-32.0, -28.0, 11.0, 5.0),
        (0.0,   38.0, 10.0, 4.0),
        (-38.0, -5.0,  9.0, 3.5),
        (38.0,   0.0,  8.0, 3.0),
        (-20.0, 38.0,  9.0, 3.0),
        (0.0,  -38.0, 11.0, 3.5),
        (20.0, -38.0,  9.0, 3.0),
    ]
    H = np.zeros_like(X)
    for cx, cy, sigma, amp in hills:
        H += amp * np.exp(-((X - cx) ** 2 + (Y - cy) ** 2) / (2 * sigma ** 2))

    # ---- gentle multi-scale noise for a natural look -------------------
    H += smooth_noise(IMG_SIZE, 8, 0.9)
    H += smooth_noise(IMG_SIZE, 16, 0.55)
    H += smooth_noise(IMG_SIZE, 32, 0.30)
    H += smooth_noise(IMG_SIZE, 64, 0.15)

    # keep everything non-negative
    H = np.clip(H, 0.0, None)

    # ---- flat victim clearings (+ mirrored, heightmap y-ambiguity) ------
    for vx, vy in VICTIM_SPOTS:
        target = float(H[
            np.unravel_index(
                np.argmin((X - vx) ** 2 + (Y - vy) ** 2), H.shape)])
        for mx, my in [(vx, vy), (vx, -vy), (-vx, vy), (-vx, -vy)]:
            d = np.sqrt((X - mx) ** 2 + (Y - my) ** 2)
            mask = np.clip((d - CLEAR_RADIUS) / CLEAR_FADE, 0.0, 1.0)
            H = H * mask + target * (1.0 - mask)

    # ---- flat launch pad (applied last so the pad is exactly 0) --------
    d_pad = np.sqrt((X - PAD_CENTER[0]) ** 2 + (Y - PAD_CENTER[1]) ** 2)
    pad_mask = np.clip((d_pad - PAD_RADIUS) / PAD_FADE, 0.0, 1.0)
    H = H * pad_mask
    H = np.clip(H, 0.0, None)

    return H


def height_at(H, x, y):
    col, row = world_to_px(x, y)
    c = int(round(np.clip(col, 0, IMG_SIZE - 1)))
    r = int(round(np.clip(row, 0, IMG_SIZE - 1)))
    return H[r, c]


def main():
    H = build_heightmap()

    pixels = np.clip(H / MAX_HEIGHT * 255.0, 0, 255).astype(np.uint8)
    Image.fromarray(pixels, mode="L").save(
        "/home/dena/ardu_ws/src/ardupilot_gazebo/worlds/"
        "hilly_sar_heightmap.png")

    lines = []
    lines.append("SAR terrain height reference "
                 "(world: 100x100 m, max height 9 m)")
    lines.append("=" * 60)
    lines.append(f"{'point':<28}{'x':>7}{'y':>7}{'z':>8}")
    lines.append("-" * 60)

    def add(name, x, y):
        z = height_at(H, x, y)
        lines.append(f"{name:<28}{x:>7.1f}{y:>7.1f}{z:>8.2f}")

    add("launch pad (iris spawn)", 0.0, 0.0)
    add("victim_1 clearing", 12.0, -10.0)
    add("victim_2 clearing", -15.0, 8.0)
    add("victim_3 clearing", 6.0, 4.0)

    lines.append("-" * 60)
    lines.append("terrain heights on a 10 m grid (for lawnmower planning):")
    for y in range(20, -45, -10):
        row = []
        for x in range(-40, 45, 10):
            row.append(f"{height_at(H, float(x), float(y)):5.1f}")
        lines.append(f"  y={y:>3}: " + " ".join(row))

    out = "\n".join(lines) + "\n"
    with open("/home/dena/ardu_ws/src/ardupilot_gazebo/worlds/"
              "sar_terrain_heights.txt", "w") as f:
        f.write(out)
    print(out)


if __name__ == "__main__":
    main()
