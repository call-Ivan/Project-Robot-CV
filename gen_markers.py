#!/usr/bin/env python3

import argparse
import os

import cv2


def main():
    p = argparse.ArgumentParser(description="Writes printable ArUco markers to markers/.")
    p.add_argument("ids", type=int, nargs="*", default=list(range(1, 10)))
    p.add_argument("--dict", default="4X4_50")
    p.add_argument("--px", type=int, default=1000, help="image side in pixels")
    p.add_argument("--out", default=os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "markers"))
    a = p.parse_args()

    dictionary = cv2.aruco.getPredefinedDictionary(getattr(cv2.aruco, "DICT_" + a.dict))
    cells = int(a.dict.split("X")[0]) + 2
    marker_px = a.px * cells // (cells + 2)
    os.makedirs(a.out, exist_ok=True)
    for marker_id in a.ids:
        img = cv2.aruco.generateImageMarker(dictionary, marker_id, marker_px)
        pad = (a.px - marker_px) // 2
        img = cv2.copyMakeBorder(img, pad, a.px - marker_px - pad, pad, a.px - marker_px - pad,
                                 cv2.BORDER_CONSTANT, value=255)
        path = os.path.join(a.out, "marker_%02d.png" % marker_id)
        cv2.imwrite(path, img)
        print(path)


if __name__ == "__main__":
    main()
