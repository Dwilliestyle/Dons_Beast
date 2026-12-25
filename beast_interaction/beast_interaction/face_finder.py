#!/usr/bin/env python3
"""
face_finder.py — front/back check for the sound localizer

Two rear microphones cannot tell front from back: a voice at -45 deg (front right)
sounds identical to one at -135 deg (rear right). The front camera's wide lens
settles it. If there is a face where the FRONT position would be, the speaker is
in front; otherwise the speaker is behind.
"""

import os
import time

import cv2
from ament_index_python.packages import get_package_share_directory

# YuNet face detector. This exact version is needed for Ubuntu 24.04's OpenCV 4.6;
# the newer 2023 model does not load there.
MODEL = 'face_detection_yunet_2022mar.onnx'
SCALE = 2.0            # enlarge the picture so distant faces are easier to find
MIN_SCORE = 0.7
BIG_FACE_PX = 90        # false alarms are nearly always huge, so a face wider than this...
BIG_FACE_SCORE = 0.9    # ...needs a higher score

_detector = None


def face_offsets(frame):
    """Horizontal position of each face: -1 = left edge, 0 = centre, +1 = right edge."""
    global _detector
    big = cv2.resize(frame, None, fx=SCALE, fy=SCALE)
    h, w = big.shape[:2]
    if _detector is None:
        path = os.path.join(get_package_share_directory('beast_interaction'), 'models', MODEL)
        _detector = cv2.FaceDetectorYN.create(path, '', (w, h), MIN_SCORE)
    _detector.setInputSize((w, h))
    _, faces = _detector.detect(big)
    if faces is None:
        return []
    return [float((f[0] + f[2] / 2) / (w / 2) - 1.0) for f in faces
            if f[2] / SCALE < BIG_FACE_PX or f[-1] >= BIG_FACE_SCORE]


def mirror_to_front(angle_deg):
    """The front position that sounds the same as this rear angle: -135 -> -45, 180 -> 0."""
    return (180.0 if angle_deg >= 0 else -180.0) - angle_deg


def face_matches(offset, front_deg, half_fov_deg=75.0, tolerance=0.45):
    """Is this face roughly where a speaker at front_deg would appear?"""
    expected = -front_deg / half_fov_deg       # positive angle = left = negative offset
    return abs(offset - expected) <= tolerance


def speaker_in_front(front_deg, camera=0, half_fov_deg=75.0, look_time=1.2):
    """
    Look for a face near front_deg.
    Returns True (face there), False (nobody there) or None (camera not available).
    """
    cap = cv2.VideoCapture(camera, cv2.CAP_V4L2)
    try:
        if not cap.isOpened():
            return None
        for _ in range(8):                     # let the exposure settle
            cap.read()
        got_picture = False
        end = time.time() + look_time
        while time.time() < end:
            ok, frame = cap.read()
            if not ok:
                continue
            got_picture = True
            if any(face_matches(x, front_deg, half_fov_deg) for x in face_offsets(frame)):
                return True
        return False if got_picture else None
    finally:
        cap.release()
