"""vision.py — deteksi ONNX via cv2.dnn (menggantikan ultralytics .pt tanpa torch)."""
import cv2
import os
import numpy as np


class _Box:
    __slots__ = ("cls", "xyxy", "conf")
    def __init__(self, cls, xyxy, conf):
        self.cls = [int(cls)]
        self.xyxy = [[float(v) for v in xyxy]]
        self.conf = [float(conf)]


class _Boxes:
    def __init__(self, items): self._items = items
    def __len__(self): return len(self._items)
    def __iter__(self): return iter(self._items)


class _Result:
    def __init__(self, items):
        self.boxes = _Boxes(items)


def _letterbox(img, new_shape=(256, 256), stride=32):
    h, w = img.shape[:2]
    r = min(new_shape[0] / h, new_shape[1] / w)
    new_unpad = (int(round(w * r)), int(round(h * r)))
    dw = np.mod(new_shape[1] - new_unpad[0], stride) / 2
    dh = np.mod(new_shape[0] - new_unpad[1], stride) / 2
    if (w, h) != new_unpad:
        img = cv2.resize(img, new_unpad, interpolation=cv2.INTER_LINEAR)
    top, bottom = int(round(dh - 0.1)), int(round(dh + 0.1))
    left, right = int(round(dw - 0.1)), int(round(dw + 0.1))
    img = cv2.copyMakeBorder(img, top, bottom, left, right,
                             cv2.BORDER_CONSTANT, value=(114, 114, 114))
    return img, r, (left, top)


class OnnxYOLO:
    def __init__(self, model_path):
        self.path = model_path
        # ganti ekstensi .pt ke .onnx di models/ jika path menunjuk ke weight lama
        p = model_path
        if p.endswith(".pt"):
            base = os.path.basename(p).replace(".pt", ".onnx")
            cand = os.path.join(os.path.dirname(__file__), "..", "models", base)
            if os.path.exists(cand):
                p = cand
        if not os.path.exists(p):
            # fallback cari di models/
            name = os.path.basename(p)
            for alt in ("best5.onnx", "box_hijau.onnx", "blue_box.onnx", "red_box.onnx"):
                if alt in name or name.split(".")[0] in alt:
                    cand = os.path.join(os.path.dirname(__file__), "..", "models", alt)
                    if os.path.exists(cand):
                        p = cand
                        break
        self.net = cv2.dnn.readNetFromONNX(p)

    def to(self, device):
        return self

    def __call__(self, frame, verbose=False, imgsz=256, half=False, device='cpu', conf=0.25):
        fh, fw = frame.shape[:2]
        size = int(imgsz or 256)
        lb, ratio, (pad_x, pad_y) = _letterbox(frame, (size, size))
        blob = cv2.dnn.blobFromImage(lb, 1.0 / 255.0, (lb.shape[1], lb.shape[0]), swapRB=True, crop=False)
        self.net.setInput(blob)
        out = self.net.forward()
        arr = np.squeeze(out, axis=0).T
        if arr.shape[1] < 5:
            arr = np.squeeze(out, axis=0)
            if arr.shape[0] < arr.shape[1]:
                arr = arr.T
        boxes = arr[:, :4]
        scores_all = arr[:, 4:]
        if scores_all.shape[1] == 1:
            cls_ids = np.zeros(len(arr), dtype=int)
            confs = scores_all[:, 0]
        else:
            cls_ids = np.argmax(scores_all, axis=1)
            confs = np.max(scores_all, axis=1)
        xyxy, sc, cl = [], [], []
        for i in np.where(confs >= float(conf))[0]:
            cx, cy, w, h = boxes[i]
            x1 = max(0, min(fw - 1, (cx - w / 2 - pad_x) / ratio))
            y1 = max(0, min(fh - 1, (cy - h / 2 - pad_y) / ratio))
            x2 = max(0, min(fw - 1, (cx + w / 2 - pad_x) / ratio))
            y2 = max(0, min(fh - 1, (cy + h / 2 - pad_y) / ratio))
            xyxy.append((x1, y1, x2, y2))
            sc.append(float(confs[i]))
            cl.append(int(cls_ids[i]))
        if xyxy:
            xywh = [[x1, y1, x2 - x1, y2 - y1] for x1, y1, x2, y2 in xyxy]
            idx = cv2.dnn.NMSBoxes(xywh, sc, float(conf), 0.7)
            if idx is not None and len(idx) > 0:
                kept = [int(i) for i in np.array(idx).reshape(-1)]
                items = [_Box(cl[i], xyxy[i], sc[i]) for i in kept]
                return [_Result(items)]
        return [_Result([])]
