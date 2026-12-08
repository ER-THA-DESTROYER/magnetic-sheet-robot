"""Synthetic side-view camera frames of the sheet.

Used to make placeholder ("dummy") videos for developing the tracking and
comparison pipeline before real experiment videos exist, and to test the
tracker against a known shape. Frames made here are simulation output and
must never be presented as experimental recordings.

Units: shape points in mm, x to the right, y = height above the ground
surface. Pixel (col, row) = (ox + x * ppm, oy - y * ppm) for origin (ox, oy).
"""
import cv2
import numpy as np

BACKGROUND, SUBSTRATE, SHEET = 205, 120, 45   # gray levels
_SHIFT = 4                                     # sub-pixel bits for drawing


def _to_px(points_mm, px_per_mm, origin_px):
    p = np.asarray(points_mm, dtype=float)
    return np.column_stack([origin_px[0] + p[:, 0] * px_per_mm,
                            origin_px[1] - p[:, 1] * px_per_mm])


def render_side_view(centerline_mm, thickness_mm, px_per_mm, size, origin_px,
                     decorations=False, caption="", rng=None):
    """Gray uint8 frame (height, width) of a sheet with square-cut ends.

    decorations: add the substrate, a 1 mm scale bar, uneven lighting, blur
    and (if rng is given) sensor noise, to look like a camera frame.
    """
    width, height = size
    img = np.full((height, width), float(BACKGROUND), dtype=np.float32)

    c = np.asarray(centerline_mm, dtype=float)
    tangent = np.gradient(c, axis=0)
    tangent /= np.linalg.norm(tangent, axis=1, keepdims=True)
    normal = np.column_stack([-tangent[:, 1], tangent[:, 0]])
    outline = np.vstack([c + normal * thickness_mm / 2,
                         (c - normal * thickness_mm / 2)[::-1]])
    poly = np.round(_to_px(outline, px_per_mm, origin_px) * 2**_SHIFT).astype(np.int32)
    cv2.fillPoly(img, [poly], float(SHEET), lineType=cv2.LINE_AA, shift=_SHIFT)

    if decorations:
        img = np.clip(img, 0, 255).astype(np.uint8)
        img[origin_px[1]:, :] = SUBSTRATE
        x0, y0 = 30, 60
        cv2.rectangle(img, (x0, y0), (x0 + int(round(px_per_mm)), y0 + 5), 30, -1)
        cv2.putText(img, "1 mm", (x0, y0 + 26), cv2.FONT_HERSHEY_SIMPLEX, 0.5, 30, 1,
                    cv2.LINE_AA)
        if caption:
            cv2.putText(img, caption, (30, 30), cv2.FONT_HERSHEY_SIMPLEX, 0.55, 30, 1,
                        cv2.LINE_AA)
        lighting = np.linspace(0.93, 1.05, width, dtype=np.float32)[None, :]
        img = cv2.GaussianBlur(img.astype(np.float32) * lighting, (0, 0), 1.2)
        if rng is not None:
            img = img + rng.normal(0.0, 5.0, img.shape).astype(np.float32)
    return np.clip(img, 0, 255).astype(np.uint8)
