"""vision.py — deteksi ONNX ringan (onnxruntime bila ada, fallback cv2.dnn).

Tidak butuh torch/ultralytics. Jumlah thread OpenCV dibatasi lewat env
ASV_CV_THREADS (default 2) supaya thread kontrol 30 Hz tidak kelaparan CPU.
"""
import os

import cv2
import numpy as np

cv2.setNumThreads(int(os.getenv("ASV_CV_THREADS", "2")))

try:
    import onnxruntime as _ort
except Exception:  # tidak terpasang / Python terlalu baru (Arch/CachyOS)
    _ort = None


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

def _as_rows(out):
    """Normalisasi keluaran ONNX YOLO menjadi bentuk (N, 4+nc).

    Model di repo ini keluarnya bisa [1,N,F] maupun [1,F,N] dengan F = 4+nc
    (nc 1..3: box_hijau 5, buoy 6, blue/red box 5/7). Heuristik: bila dimensi
    terkecil (selain batch) adalah jumlah fitur (4+nc) dan cukup kecil, maka
    fitur ada di axis 0 dan perlu transposisi. Return None bila tak dikenali.
    """
    arr = np.squeeze(np.asarray(out))
    if arr.ndim == 3 and arr.shape[0] == 1:
        arr = arr.reshape(arr.shape[1], arr.shape[2])
    if arr.ndim != 2 or arr.size == 0:
        return None
    rows, cols = arr.shape
    if 1 <= rows - 4 <= 3 and rows <= cols:
        arr = arr.T
    arr = np.asarray(arr, dtype=np.float32)
    if arr.ndim != 2 or not (5 <= arr.shape[1] <= 7) or arr.shape[0] < 1:
        return None
    if not np.all(np.isfinite(arr[:, :5])):
        return None
    return arr


class OnnxYOLO:
    def __init__(self, model_path, clahe=True):
        self.path = model_path
        # ganti ekstensi .pt ke .onnx di modules/models/ jika path menunjuk ke weight lama
        p = model_path
        if p.endswith(".pt"):
            base = os.path.basename(p).replace(".pt", ".onnx")
            cand = os.path.join(os.path.dirname(os.path.abspath(__file__)), "models", base)
            if os.path.exists(cand):
                p = cand
        if not os.path.exists(p):
            # fallback cari di modules/models/
            name = os.path.basename(p)
            for alt in ("best5.onnx", "box_hijau.onnx", "blue_box.onnx", "red_box.onnx"):
                if alt in name or name.split(".")[0] in alt:
                    cand = os.path.join(os.path.dirname(os.path.abspath(__file__)), "models", alt)
                    if os.path.exists(cand):
                        p = cand
                        break
        self.path_resolved = p
        # CLAHE dibuat sekali; diterapkan setelah resize agar hemat CPU.
        # Toggle: vision_filter.clahe di tuning JSON atau env ASV_CLAHE=0/1.
        self.clahe_enabled = bool(clahe)
        self.clahe = cv2.createCLAHE(clipLimit=2.5, tileGridSize=(8, 8))
        self.last_raw_max_conf = 0.0
        self.last_raw_shape = None
        self.runtime = "opencv"
        self.session = None
        self.input_name = None
        if _ort is not None:
            try:
                opts = _ort.SessionOptions()
                opts.intra_op_num_threads = int(os.getenv("ASV_ORT_THREADS", "2"))
                opts.inter_op_num_threads = 1
                opts.graph_optimization_level = _ort.GraphOptimizationLevel.ORT_ENABLE_ALL
                self.session = _ort.InferenceSession(p, sess_options=opts,
                                                     providers=["CPUExecutionProvider"])
                self.input_name = self.session.get_inputs()[0].name
                self.runtime = "onnxruntime"
            except Exception:
                self.session = None
        if self.session is None:
            self.net = cv2.dnn.readNetFromONNX(p)
            self.net.setPreferableBackend(cv2.dnn.DNN_BACKEND_OPENCV)
            self.net.setPreferableTarget(cv2.dnn.DNN_TARGET_CPU)

    def to(self, device):
        return self

    def _enhance(self, img_bgr):
        """CLAHE pada kanal L (LAB) untuk gambar yang sudah di-resize."""
        lab = cv2.cvtColor(img_bgr, cv2.COLOR_BGR2LAB)
        l, a, b = cv2.split(lab)
        l = self.clahe.apply(l)
        return cv2.cvtColor(cv2.merge((l, a, b)), cv2.COLOR_LAB2BGR)

    def __call__(self, frame, verbose=False, imgsz=256, half=False, device='cpu', conf=0.25):
        fh, fw = frame.shape[:2]
        size = int(imgsz or 256)
        lb, ratio, (pad_x, pad_y) = _letterbox(frame, (size, size))
        if self.clahe_enabled:
            lb = self._enhance(lb)
        blob = cv2.dnn.blobFromImage(lb, 1.0 / 255.0, (lb.shape[1], lb.shape[0]), swapRB=True, crop=False)
        if self.session is not None:
            out = self.session.run(None, {self.input_name: blob})[0]
        else:
            self.net.setInput(blob)
            out = self.net.forward()

        self.last_raw_shape = tuple(np.asarray(out).shape)
        arr = _as_rows(out)
        if arr is None:
            return [_Result([])]

        boxes = arr[:, :4]
        scores_all = arr[:, 4:]
        self.last_raw_max_conf = float(np.max(scores_all)) if scores_all.size else 0.0
        if scores_all.shape[1] == 1:
            cls_ids = np.zeros(len(arr), dtype=int)
            confs = scores_all[:, 0]
        else:
            cls_ids = np.argmax(scores_all, axis=1)
            confs = np.max(scores_all, axis=1)

        kept_all = []
        for c in np.unique(cls_ids):
            mask = (confs >= float(conf)) & (cls_ids == c)
            idxs = np.where(mask)[0]
            if len(idxs) == 0:
                continue
            xyxy_c, sc_c, cl_c = [], [], []
            for i in idxs:
                cx, cy, w, h = boxes[i]
                x1 = max(0, min(fw - 1, (cx - w / 2 - pad_x) / ratio))
                y1 = max(0, min(fh - 1, (cy - h / 2 - pad_y) / ratio))
                x2 = max(0, min(fw - 1, (cx + w / 2 - pad_x) / ratio))
                y2 = max(0, min(fh - 1, (cy + h / 2 - pad_y) / ratio))
                xyxy_c.append((x1, y1, x2, y2))
                sc_c.append(float(confs[i]))
                cl_c.append(int(cls_ids[i]))
            # NMS per kelas: buoy merah & hijau berdekatan tidak saling hapus
            xywh = [[x1, y1, x2 - x1, y2 - y1] for x1, y1, x2, y2 in xyxy_c]
            idx = cv2.dnn.NMSBoxes(xywh, sc_c, float(conf), 0.7)
            if idx is not None and len(idx) > 0:
                for j in np.array(idx).reshape(-1):
                    kept_all.append(_Box(cl_c[int(j)], xyxy_c[int(j)], sc_c[int(j)]))
        return [_Result(kept_all)]
