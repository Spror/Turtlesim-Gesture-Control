#!/usr/bin/env python3
"""
Interactive YCrCb skin-colour calibration tool.

Move the sliders until only the hand stays visible, then use the values as the
gesture_detection node's `lower_bound` / `upper_bound` parameters.
"""

import argparse
import sys

import cv2
import dearpygui.dearpygui as dpg
import numpy as np

# Initial slider positions - keep in sync with config/gesture_detection.yaml
SLIDERS = {'Ymin': 0, 'Crmin': 135, 'Cbmin': 77, 'Ymax': 255, 'Crmax': 173, 'Cbmax': 127}
# Same kernel as HandDetector, so the preview matches what the node sees
KERNEL = cv2.getStructuringElement(cv2.MORPH_RECT, (5, 5))


def get_slider_values():
    """Return ((Y, Cr, Cb) min, (Y, Cr, Cb) max) - same channel order as COLOR_BGR2YCrCb."""
    values = [dpg.get_value(tag) for tag in SLIDERS]
    return tuple(values[:3]), tuple(values[3:])


def to_texture(frame):
    """Convert a BGR uint8 frame into the flat RGB float32 buffer Dear PyGui expects."""
    rgb = np.flip(frame, 2).ravel()
    return np.asarray(rgb, dtype=np.float32) / 255.0


def parse_arguments():
    parser = argparse.ArgumentParser(description='Interactive YCrCb skin-colour calibration.')
    parser.add_argument('--camera-index', type=int, default=0,
                        help='OpenCV camera index, as in the camera_index node parameter '
                             '(default: %(default)s)')
    return parser.parse_args()


def main():
    camera_index = parse_arguments().camera_index
    cap = cv2.VideoCapture(camera_index)
    if not cap.isOpened():
        print(f'Failed to open camera {camera_index}', file=sys.stderr)
        return 1

    ret, frame = cap.read()
    if not ret:
        print('Frame reading failure', file=sys.stderr)
        cap.release()
        return 1

    dpg.create_context()
    dpg.create_viewport(title='YCrCb Camera Filter', width=1240, height=480, resizable=False)

    with dpg.window(label='YCrCb sliders', width=600, height=480, pos=(0, 0),
                    no_move=True, no_close=True, no_collapse=True, no_resize=True):
        for tag, default in SLIDERS.items():
            dpg.add_slider_int(label=tag, tag=tag, default_value=default, max_value=255)

    with dpg.texture_registry(show=False):
        dpg.add_raw_texture(frame.shape[1], frame.shape[0], to_texture(frame),
                            tag='texture_tag', format=dpg.mvFormat_Float_rgb)

    with dpg.window(label='Camera View', pos=(600, 0),
                    no_move=True, no_close=True, no_collapse=True, no_resize=True):
        dpg.add_image('texture_tag')

    dpg.setup_dearpygui()
    dpg.show_viewport()

    exit_code = 0
    while dpg.is_dearpygui_running():
        ret, frame = cap.read()
        if not ret:
            print('Frame reading failure', file=sys.stderr)
            exit_code = 1
            break

        lower, upper = get_slider_values()
        ycrcb_frame = cv2.cvtColor(frame, cv2.COLOR_BGR2YCrCb)

        mask = cv2.inRange(ycrcb_frame, np.array(lower), np.array(upper))
        mask = cv2.erode(mask, KERNEL, iterations=1)
        mask = cv2.dilate(mask, KERNEL, iterations=2)

        filtered_frame = cv2.bitwise_and(frame, frame, mask=mask)
        dpg.set_value('texture_tag', to_texture(filtered_frame))
        dpg.render_dearpygui_frame()

    cap.release()
    dpg.destroy_context()
    return exit_code


if __name__ == '__main__':
    sys.exit(main())
