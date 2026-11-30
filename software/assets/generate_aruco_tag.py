"""
Utility Script: Generates printable ArUco Fiducial Markers
- ID 42: Rover Dorsal Tracking Tag (Vision-Guided-Intralogistics-AMR Chassis)
- ID 0:  Ground Anchor Origin Tag (Warehouse Floor World Origin)
- Combined Sheet: Side-by-Side sheet with NO outer borders - cut down the center only!
Project: Vision-Guided-Intralogistics-AMR | CSE435 - Robotics
"""

import cv2
import numpy as np
import os

MARKER_SIZE = 800         # High-resolution marker body (pixels)
BORDER_SIDE = 60          # White quiet-zone margin (top, left, right)
BORDER_BOTTOM = 80        # Bottom margin for clean, balanced typography

try:
    aruco_dict = cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_6X6_250)
    has_modern_aruco = True
except AttributeError:
    aruco_dict = cv2.aruco.Dictionary_get(cv2.aruco.DICT_6X6_250)
    has_modern_aruco = False


def create_marker_with_title(marker_id: int, title: str) -> np.ndarray:
    """
    Renders an ArUco marker with a white quiet-zone border and a crisp centered title below.
    """
    if has_modern_aruco:
        marker_img = cv2.aruco.generateImageMarker(aruco_dict, marker_id, MARKER_SIZE)
    else:
        marker_img = cv2.aruco.drawMarker(aruco_dict, marker_id, MARKER_SIZE)

    # Add white borders (Top, Bottom, Left, Right)
    bordered = cv2.copyMakeBorder(
        marker_img,
        BORDER_SIDE, BORDER_BOTTOM, BORDER_SIDE, BORDER_SIDE,
        cv2.BORDER_CONSTANT,
        value=255
    )

    # Convert to BGR for smooth anti-aliased font rendering
    canvas = cv2.cvtColor(bordered, cv2.COLOR_GRAY2BGR)
    total_w = canvas.shape[1]

    # Draw centered title
    font = cv2.FONT_HERSHEY_DUPLEX
    scale = 1.05
    thickness = 2
    text_size, _ = cv2.getTextSize(title, font, scale, thickness)
    pos_x = (total_w - text_size[0]) // 2
    pos_y = BORDER_SIDE + MARKER_SIZE + 52

    cv2.putText(canvas, title, (pos_x, pos_y),
                font, scale, (20, 20, 20), thickness, cv2.LINE_AA)

    return canvas


def build_printable_sheet(img_42: np.ndarray, img_0: np.ndarray) -> np.ndarray:
    """
    Combines both markers side-by-side with zero outer borders.
    Includes only a single subtle center dividing line so you only need one scissors cut down the middle!
    """
    h, w, c = img_42.shape

    # Directly join both cards horizontally
    sheet = np.hstack([img_42, img_0])

    # Draw a single faint center guide line where the two cards meet
    cv2.line(sheet, (w, 0), (w, h), (220, 220, 220), 1, cv2.LINE_AA)

    return sheet


def main():
    script_dir = os.path.dirname(os.path.abspath(__file__))

    # 1. Rover Tag (ID: 42)
    img_42 = create_marker_with_title(
        marker_id=42,
        title="ROVER TAG (ID: 42)"
    )
    path_42 = os.path.join(script_dir, "aruco_marker_42.png")
    cv2.imwrite(path_42, img_42)
    print(f"[SUCCESS] Saved: {path_42} (Shape: {img_42.shape})")

    # 2. Ground Anchor Origin (ID: 0)
    img_0 = create_marker_with_title(
        marker_id=0,
        title="WORLD ORIGIN (ID: 0)"
    )
    path_0 = os.path.join(script_dir, "aruco_marker_0.png")
    cv2.imwrite(path_0, img_0)
    print(f"[SUCCESS] Saved: {path_0} (Shape: {img_0.shape})")

    # 3. Clean Printable Sheet without outer borders (Cut down the middle only)
    sheet = build_printable_sheet(img_42, img_0)
    path_sheet = os.path.join(script_dir, "aruco_markers_printable_sheet.png")
    cv2.imwrite(path_sheet, sheet)
    print(f"[SUCCESS] Saved Clean Printable Sheet: {path_sheet} (Shape: {sheet.shape})")

    print("\n[DONE] Ready! Print sheet and make ONE cut down the center dividing line.")


if __name__ == "__main__":
    main()
