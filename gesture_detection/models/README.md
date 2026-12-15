# Hand detection models

MediaPipe hand models, taken as ONNX files from [OpenCV Zoo](https://github.com/opencv/opencv_zoo).
Apache License 2.0, see `LICENSE`.

| File                  | Source in OpenCV Zoo                                                              | Changes |
|-----------------------|-----------------------------------------------------------------------------------|---------|
| `palm_detection.onnx` | `models/palm_detection_mediapipe/palm_detection_mediapipe_2023feb.onnx`           | none    |
| `hand_landmarks.onnx` | `models/handpose_estimation_mediapipe/handpose_estimation_mediapipe_2023feb.onnx` | converted with `convert_hand_landmarks.py` |

OpenCV 4.6 (Ubuntu 24.04) cannot load the original hand model. The conversion only rewrites
operators into equivalent older forms; the outputs stay the same. To repeat it:

```bash
pip install onnx
python3 convert_hand_landmarks.py handpose_estimation_mediapipe_2023feb.onnx hand_landmarks.onnx
```
