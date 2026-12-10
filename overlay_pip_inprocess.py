"""
overlay_pip_inprocess.py - In-process Picture-in-Picture video overlay.

Does NOT execute ffmpeg.exe (bypasses Windows AppLocker / IT execution rules).
Uses OpenCV and PyAV directly in-process via C DLLs.
"""

from math import isfinite
from fractions import Fraction
from pathlib import Path
import av
import cv2
import numpy as np

# =============================================================================
# CONFIGURATION  -  edit this section
# =============================================================================

MAIN_VIDEO    = "BrakeModuleBugDetect.mp4"
OVERLAY_VIDEO = "BrakeModuleBugFault.mp4"
OUTPUT_VIDEO  = "AgentDiagnoseFalseFailure.mp4"

# MAIN_VIDEO    = "BrakemodulecorrectFltBodydetect.mp4"
# OVERLAY_VIDEO = "BrakeCorrectFaultBodyfault.mp4"
# OUTPUT_VIDEO  = "AgentDiagnoseTrueFailure.mp4"


# ---- SYNC / TIMING (seconds) ------------------------------------------------
# Both clips are aligned at 0 s; only their relative offset can change.
# +N: overlay starts N s into the main video.  -N: overlay is N s ahead (its first N s are skipped).
OVERLAY_TIME_SHIFT = -27
OVERLAY_DURATION   = None   # Seconds of overlay clip time to show; None = until the overlay ends

# ---- LAYOUT -----------------------------------------------------------------
CORNER             = "top-right"  # top-right | top-left | bottom-right | bottom-left
OVERLAY_WIDTH_FRAC = 0.40         # Overlay width as fraction of main width
MARGIN             = 24           # Pixel gap from frame edge
BORDER_PX          = 4            # Border width around overlay (0 = none)
BORDER_COLOR       = (255, 255, 255)  # BGR: white

# ---- OUTPUT ENCODING --------------------------------------------------------
OUTPUT_FPS   = None  # Cap the frame rate (e.g. 15); None keeps the source FPS
OUTPUT_SCALE = 1.0   # Scale the width and height (e.g. 0.5); 1.0 keeps source resolution
OUTPUT_BITRATE = 2_500_000  # H.264 target bitrate in bits/second (about 190 MB per 10 min)

# ---- PREVIEW (fast iteration) -----------------------------------------------
# Render only the first PREVIEW_SECONDS of the main video (always from 0 s).
PREVIEW_SECONDS = None # Set to e.g. 5.0 for quick test, None for full render

# =============================================================================
# IMPLEMENTATION
# =============================================================================

BASE_DIR = Path(__file__).parent

def get_corner_xy(corner: str, main_w: int, main_h: int, pip_w: int, pip_h: int, margin: int) -> tuple[int, int]:
    if corner == "top-right":
        return main_w - pip_w - margin, margin
    elif corner == "top-left":
        return margin, margin
    elif corner == "bottom-right":
        return main_w - pip_w - margin, main_h - pip_h - margin
    elif corner == "bottom-left":
        return margin, main_h - pip_h - margin
    return main_w - pip_w - margin, margin

def main():
    if OUTPUT_FPS is not None and (not isfinite(OUTPUT_FPS) or OUTPUT_FPS <= 0):
        raise ValueError("OUTPUT_FPS must be a positive finite number or None.")
    if not 0 < OUTPUT_SCALE <= 1:
        raise ValueError("OUTPUT_SCALE must be greater than 0 and at most 1.")
    if not isfinite(OUTPUT_BITRATE) or OUTPUT_BITRATE <= 0:
        raise ValueError("OUTPUT_BITRATE must be a positive finite number.")
    if not isfinite(OVERLAY_TIME_SHIFT):
        raise ValueError("OVERLAY_TIME_SHIFT must be a finite number of seconds.")
    if OVERLAY_DURATION is not None and (not isfinite(OVERLAY_DURATION) or OVERLAY_DURATION <= 0):
        raise ValueError("OVERLAY_DURATION must be a positive finite number or None.")

    main_path = BASE_DIR / MAIN_VIDEO
    overlay_path = BASE_DIR / OVERLAY_VIDEO
    output_path = BASE_DIR / OUTPUT_VIDEO

    if not main_path.exists():
        raise FileNotFoundError(f"Main video not found: {main_path}")
    if not overlay_path.exists():
        raise FileNotFoundError(f"Overlay video not found: {overlay_path}")
    try:
        with open(output_path, "ab"):
            pass
    except PermissionError as e:
        raise PermissionError(
            f"Cannot write {output_path}. Close any player/preview using it, "
            f"or set OUTPUT_VIDEO to a new filename."
        ) from e

    cap_main = cv2.VideoCapture(str(main_path))
    cap_overlay = cv2.VideoCapture(str(overlay_path))

    source_fps = cap_main.get(cv2.CAP_PROP_FPS)
    has_source_fps = isfinite(source_fps) and source_fps > 0
    fps = source_fps if has_source_fps else 30.0
    output_fps = min(OUTPUT_FPS, fps) if OUTPUT_FPS is not None else fps
    main_w = int(cap_main.get(cv2.CAP_PROP_FRAME_WIDTH))
    main_h = int(cap_main.get(cv2.CAP_PROP_FRAME_HEIGHT))
    total_frames = int(cap_main.get(cv2.CAP_PROP_FRAME_COUNT))

    output_size = (main_w, main_h)
    if OUTPUT_SCALE < 1:
        output_size = tuple(max(2, int(dim * OUTPUT_SCALE) // 2 * 2) for dim in output_size)

    ov_w = int(cap_overlay.get(cv2.CAP_PROP_FRAME_WIDTH))
    ov_h = int(cap_overlay.get(cv2.CAP_PROP_FRAME_HEIGHT))
    ov_aspect = ov_h / ov_w if ov_w > 0 else 9 / 16
    ov_fps = cap_overlay.get(cv2.CAP_PROP_FPS)
    if not (isfinite(ov_fps) and ov_fps > 0):
        ov_fps = fps
    overlay_appear_at = max(0.0, OVERLAY_TIME_SHIFT)

    # Target overlay dimensions
    pip_core_w = int(main_w * OVERLAY_WIDTH_FRAC)
    pip_core_h = int(pip_core_w * ov_aspect)
    pip_total_w = pip_core_w + 2 * BORDER_PX
    pip_total_h = pip_core_h + 2 * BORDER_PX

    x, y = get_corner_xy(CORNER, main_w, main_h, pip_total_w, pip_total_h, MARGIN)

    # Output always starts at main 0 s; a preview only limits its length.
    start_frame = 0
    max_frames = int(PREVIEW_SECONDS * fps) if PREVIEW_SECONDS is not None else total_frames

    # Overlay frames are picked by timestamp relative to the main timeline
    first_overlay_time = max(0.0, -OVERLAY_TIME_SHIFT)
    overlay_seek_frame = int(first_overlay_time * ov_fps + 1e-6)
    if overlay_seek_frame > 0:
        cap_overlay.set(cv2.CAP_PROP_POS_FRAMES, overlay_seek_frame)
    ov_index = overlay_seek_frame - 1  # index of the last grabbed overlay frame
    ov_ended = False
    cached_index = None
    cached_box = None

    print(f"Main video: {main_w}x{main_h} @ {fps:.2f} fps (~{total_frames} frames)")
    print(f"Output video: {output_size[0]}x{output_size[1]} @ {output_fps:.2f} fps")
    print(f"H.264 target bitrate: {OUTPUT_BITRATE / 1_000_000:.2f} Mbps")
    print(f"Overlay: core {pip_core_w}x{pip_core_h} at ({x}, {y}), {ov_fps:.2f} fps (frames picked by timestamp)")
    if OVERLAY_TIME_SHIFT >= 0:
        print(f"Overlay timing: overlay 0s aligned to main {OVERLAY_TIME_SHIFT:.2f}s")
    else:
        print(f"Overlay timing: overlay {-OVERLAY_TIME_SHIFT:.2f}s aligned to main 0s")
    if PREVIEW_SECONDS is not None:
        print(f"Preview window: 0.00s - {PREVIEW_SECONDS:.2f}s")
        if overlay_appear_at >= PREVIEW_SECONDS:
            print("  Warning: the overlay appears after this preview window ends.")
    print(f"Rendering {'preview of ' + str(PREVIEW_SECONDS) + 's' if PREVIEW_SECONDS else 'full video'}...")

    processed = 0
    written = 0
    container = None
    try:
        container = av.open(str(output_path), mode="w")
        # PyAV requires frame-rate fractions that fit in 32-bit integers.
        output_rate = Fraction(str(output_fps)).limit_denominator(10_000)
        stream = container.add_stream("libx264", rate=output_rate)
        stream.width, stream.height = output_size
        stream.pix_fmt = "yuv420p"
        stream.bit_rate = OUTPUT_BITRATE
        frame_time_base = 1 / output_rate
        stream.time_base = frame_time_base
        stream.options = {"preset": "veryfast"}

        while processed < max_frames:
            ret_main, frame_main = cap_main.read()
            if not ret_main:
                break

            write_frame = output_fps == fps or processed == int(written * fps / output_fps)
            current_time = (start_frame + processed) / fps
            overlay_time = current_time - OVERLAY_TIME_SHIFT
            is_overlay_active = overlay_time >= 0 and (OVERLAY_DURATION is None or overlay_time < OVERLAY_DURATION)

            if is_overlay_active and write_frame:
                target_index = int(overlay_time * ov_fps + 1e-6)
                while not ov_ended and ov_index < target_index:
                    if cap_overlay.grab():
                        ov_index += 1
                    else:
                        ov_ended = True
                if ov_index == target_index and cached_index != target_index:
                    ret_ov, frame_ov = cap_overlay.retrieve()
                    cached_index = target_index
                    cached_box = None
                    if ret_ov:
                        resized_ov = cv2.resize(frame_ov, (pip_core_w, pip_core_h), interpolation=cv2.INTER_AREA)
                        if BORDER_PX > 0:
                            cached_box = cv2.copyMakeBorder(
                                resized_ov,
                                BORDER_PX, BORDER_PX, BORDER_PX, BORDER_PX,
                                cv2.BORDER_CONSTANT,
                                value=BORDER_COLOR
                            )
                        else:
                            cached_box = resized_ov

                if cached_index == target_index and cached_box is not None:
                    frame_main[y:y+pip_total_h, x:x+pip_total_w] = cached_box

            if write_frame:
                if output_size != (main_w, main_h):
                    frame_main = cv2.resize(frame_main, output_size, interpolation=cv2.INTER_AREA)
                video_frame = av.VideoFrame.from_ndarray(frame_main, format="bgr24")
                video_frame.pts = written
                video_frame.time_base = frame_time_base
                for packet in stream.encode(video_frame):
                    container.mux(packet)
                written += 1
            processed += 1

            if processed % 300 == 0 or processed == max_frames:
                pct = (processed / max_frames) * 100
                print(f"  Frame {processed}/{max_frames} ({pct:.1f}%)")

        for packet in stream.encode():
            container.mux(packet)
    finally:
        cap_main.release()
        cap_overlay.release()
        if container is not None:
            container.close()

    print(f"\nDone! Output saved to: {output_path} ({output_path.stat().st_size / 1_000_000:.2f} MB)")
    source_fps_label = f"{source_fps:.2f} fps" if has_source_fps else "unavailable"
    print(f"Original main video frame rate: {source_fps_label}")

if __name__ == "__main__":
    main()
