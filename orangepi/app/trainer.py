import csv
import json
import os
import struct
import threading
import time
import zlib
from pathlib import Path
from typing import Any, Dict, List, Tuple

import numpy as np
from sklearn.metrics import accuracy_score, f1_score
from sklearn.model_selection import train_test_split
from sklearn.neural_network import MLPClassifier
from sklearn.preprocessing import StandardScaler

# Orden EXACTO coincidente con ACTIVITY_NAMES[5] en firmware/src/main.cpp
CLASSES = ["rest", "walk", "run", "bike", "static"]
CLASS_TO_ID = {c: i for i, c in enumerate(CLASSES)}

WINDOW_SIZE = 10
WINDOW_STEP = 5

MODEL_MAGIC = 0x52574D4C  # "RWML"
EXPECTED_FLOATS = 445     # 4 + 4 + 4*16 + 16 + 16*16 + 16 + 16*5 + 5

# Umbrales de compuerta de calidad
MIN_TEST_ACCURACY = 0.85
MIN_CLASS_F1 = 0.78


class ModelTrainer:
    def __init__(self, data_dir: Path) -> None:
        self.data_dir = Path(data_dir)
        self.data_dir.mkdir(parents=True, exist_ok=True)
        self.base_csv = self.data_dir / "dataset_base.csv"
        self.extra_csv = self.data_dir / "dataset_extra.csv"
        self.state_path = self.data_dir / "ml_state.json"
        self.latest_bin = self.data_dir / "model_latest.bin"

        self.lock = threading.Lock()
        self.is_training = False

        self.state: Dict[str, Any] = {
            "model_ver": 0,
            "accuracy": None,
            "min_class_f1": None,
            "per_class_f1": {},
            "base_rows": 0,
            "extra_rows": 0,
            "total_windows": 0,
            "rows_at_last_train": 0,
            "last_train_ts": None,
            "last_train_status": "idle",
            "last_train_msg": "Sin entrenar aún",
            "interval_minutes": 0,  # 0 = Manual
            "last_session_rows": 0,
        }
        self._load_state()
        self._ensure_extra_csv()
        self._refresh_row_counts()

    def _load_state(self) -> None:
        if self.state_path.exists():
            try:
                saved = json.loads(self.state_path.read_text(encoding="utf-8"))
                self.state.update(saved)
            except Exception:
                pass

    def _save_state(self) -> None:
        self.state_path.write_text(
            json.dumps(self.state, indent=2, ensure_ascii=False),
            encoding="utf-8",
        )

    def _ensure_extra_csv(self) -> None:
        if not self.extra_csv.exists():
            self.extra_csv.write_text(
                "t_ms,hr_bpm,corr,temp_c,speed_kmh,gps_fix,label\n",
                encoding="utf-8",
            )

    def _count_csv_rows(self, path: Path) -> int:
        if not path.exists():
            return 0
        with path.open("r", encoding="utf-8", errors="replace") as f:
            return max(0, sum(1 for _ in f) - 1)

    def _refresh_row_counts(self) -> None:
        self.state["base_rows"] = self._count_csv_rows(self.base_csv)
        self.state["extra_rows"] = self._count_csv_rows(self.extra_csv)

    def get_status(self) -> Dict[str, Any]:
        with self.lock:
            self._refresh_row_counts()
            return {
                **self.state,
                "is_training": self.is_training,
                "has_model_bin": self.latest_bin.exists(),
                "model_bin_bytes": self.latest_bin.stat().st_size if self.latest_bin.exists() else 0,
                "new_rows_pending": max(
                    0,
                    (self.state["base_rows"] + self.state["extra_rows"])
                    - int(self.state.get("rows_at_last_train", 0)),
                ),
            }

    def set_interval(self, interval_minutes: int) -> Dict[str, Any]:
        with self.lock:
            self.state["interval_minutes"] = max(0, int(interval_minutes))
            self._save_state()
            return self.get_status_unlocked()

    def get_status_unlocked(self) -> Dict[str, Any]:
        self._refresh_row_counts()
        return {
            **self.state,
            "is_training": self.is_training,
            "has_model_bin": self.latest_bin.exists(),
            "model_bin_bytes": self.latest_bin.stat().st_size if self.latest_bin.exists() else 0,
            "new_rows_pending": max(
                0,
                (self.state["base_rows"] + self.state["extra_rows"])
                - int(self.state.get("rows_at_last_train", 0)),
            ),
        }

    def append_extra_rows(self, rows: List[Dict[str, Any]]) -> int:
        if not rows:
            return 0
        with self.lock:
            self._ensure_extra_csv()
            with self.extra_csv.open("a", newline="", encoding="utf-8") as f:
                writer = csv.writer(f)
                for r in rows:
                    writer.writerow([
                        int(r["t_ms"]),
                        f"{float(r['hr_bpm']):.1f}",
                        f"{float(r.get('corr', 0.80)):.2f}",
                        f"{float(r['temp_c']):.2f}",
                        f"{float(r['speed_kmh']):.2f}",
                        int(r.get("gps_fix", 1)),
                        str(r["label"]),
                    ])
            self.state["last_session_rows"] = len(rows)
            self._refresh_row_counts()
            self._save_state()
            return len(rows)

    def discard_last_session(self) -> int:
        with self.lock:
            n = int(self.state.get("last_session_rows", 0))
            if n <= 0 or not self.extra_csv.exists():
                return 0
            lines = self.extra_csv.read_text(encoding="utf-8").splitlines()
            if len(lines) <= 1:
                self.state["last_session_rows"] = 0
                self._save_state()
                return 0
            keep = max(1, len(lines) - n)
            removed = len(lines) - keep
            self.extra_csv.write_text("\n".join(lines[:keep]) + "\n", encoding="utf-8")
            self.state["last_session_rows"] = 0
            self._refresh_row_counts()
            self._save_state()
            return removed

    def _load_windows(self) -> Tuple[np.ndarray, np.ndarray]:
        by_class: Dict[str, List[Tuple[float, float]]] = {c: [] for c in CLASSES}
        for csv_path in (self.base_csv, self.extra_csv):
            if not csv_path.exists():
                continue
            with csv_path.open("r", encoding="utf-8", errors="replace") as f:
                reader = csv.DictReader(f)
                for row in reader:
                    lbl = str(row.get("label", "")).strip()
                    if lbl not in CLASS_TO_ID:
                        continue
                    try:
                        hr = float(row["hr_bpm"])
                        spd = float(row["speed_kmh"])
                    except (KeyError, ValueError, TypeError):
                        continue
                    if hr <= 0.0:
                        continue
                    by_class[lbl].append((hr, spd))

        X_list, y_list = [], []
        for cls in CLASSES:
            pts = by_class[cls]
            cid = CLASS_TO_ID[cls]
            for i in range(0, len(pts) - WINDOW_SIZE + 1, WINDOW_STEP):
                win = pts[i : i + WINDOW_SIZE]
                hrs = [p[0] for p in win]
                spds = [p[1] for p in win]
                X_list.append([
                    float(np.mean(hrs)),
                    float(np.std(hrs)),
                    float(np.mean(spds)),
                    float(np.std(spds)),
                ])
                y_list.append(cid)

        if not X_list:
            return np.empty((0, 4), dtype=np.float32), np.empty((0,), dtype=np.int32)
        return np.array(X_list, dtype=np.float32), np.array(y_list, dtype=np.int32)

    @staticmethod
    def _pack_model_bin(
        version: int,
        scaler: StandardScaler,
        clf: MLPClassifier,
    ) -> bytes:
        w1, w2, w3 = clf.coefs_
        b1, b2, b3 = clf.intercepts_

        # Verificar dimensiones exactas 4 -> 16 -> 16 -> 5
        assert w1.shape == (4, 16) and b1.shape == (16,)
        assert w2.shape == (16, 16) and b2.shape == (16,)
        assert w3.shape == (16, 5) and b3.shape == (5,)

        floats: List[float] = []
        floats.extend(scaler.mean_.astype(np.float32).tolist())
        floats.extend(scaler.scale_.astype(np.float32).tolist())
        floats.extend(w1.astype(np.float32).ravel().tolist())
        floats.extend(b1.astype(np.float32).ravel().tolist())
        floats.extend(w2.astype(np.float32).ravel().tolist())
        floats.extend(b2.astype(np.float32).ravel().tolist())
        floats.extend(w3.astype(np.float32).ravel().tolist())
        floats.extend(b3.astype(np.float32).ravel().tolist())

        assert len(floats) == EXPECTED_FLOATS
        payload = struct.pack(f"<II{EXPECTED_FLOATS}f", version, EXPECTED_FLOATS, *floats)
        crc = zlib.crc32(payload) & 0xFFFFFFFF
        header = struct.pack("<IIII", MODEL_MAGIC, version, EXPECTED_FLOATS, crc)
        return header + payload[8:]  # header (16B) + 445 float32 (1780B) = 1796B

    def train(self, force: bool = False) -> Dict[str, Any]:
        with self.lock:
            if self.is_training:
                return {"ok": False, "reason": "Ya hay un entrenamiento en curso"}
            self.is_training = True
            self._refresh_row_counts()
            total_rows = self.state["base_rows"] + self.state["extra_rows"]

        try:
            if not force and self.latest_bin.exists():
                pending = total_rows - int(self.state.get("rows_at_last_train", 0))
                if pending < 10:
                    with self.lock:
                        self.state["last_train_status"] = "skipped"
                        self.state["last_train_msg"] = f"Omitido: solo {pending} filas nuevas (<10)."
                        self._save_state()
                    return {"ok": False, "skipped": True, "reason": self.state["last_train_msg"]}

            X, y = self._load_windows()
            if len(X) < 50 or len(np.unique(y)) < len(CLASSES):
                msg = "Datos insuficientes o faltan clases para entrenar."
                with self.lock:
                    self.state["last_train_status"] = "rejected"
                    self.state["last_train_msg"] = msg
                    self._save_state()
                return {"ok": False, "reason": msg}

            # División 80% train / 20% test estratificada (early_stopping usa 20% de train como val)
            X_train, X_test, y_train, y_test = train_test_split(
                X, y, test_size=0.20, random_state=42, stratify=y
            )

            scaler = StandardScaler()
            X_train_s = scaler.fit_transform(X_train)
            X_test_s = scaler.transform(X_test)

            # Balanceo por clase para que sesiones largas no sesguen el modelo
            counts = np.bincount(y_train, minlength=len(CLASSES))
            class_weights = len(y_train) / (len(CLASSES) * np.maximum(counts, 1))
            # Suavizado ligero para no sobre-amplificar clases pequeñas
            sample_weights = np.sqrt(class_weights[y_train])

            clf = MLPClassifier(
                hidden_layer_sizes=(16, 16),
                activation="relu",
                solver="adam",
                alpha=1e-3,
                learning_rate_init=0.005,
                max_iter=400,
                early_stopping=True,
                validation_fraction=0.20,
                n_iter_no_change=25,
                random_state=42,
            )
            clf.fit(X_train_s, y_train, sample_weight=sample_weights)

            y_pred = clf.predict(X_test_s)
            acc = float(accuracy_score(y_test, y_pred))
            f1s = f1_score(y_test, y_pred, labels=list(range(len(CLASSES))), average=None, zero_division=0)
            per_class_f1 = {CLASSES[i]: round(float(f1s[i]), 4) for i in range(len(CLASSES))}
            min_f1 = float(np.min(f1s))

            # Compuerta de calidad
            prev_acc = self.state.get("accuracy")
            if acc < MIN_TEST_ACCURACY or min_f1 < MIN_CLASS_F1:
                msg = (
                    f"Rechazado por compuerta de calidad: acc={acc*100:.1f}% "
                    f"(min {MIN_TEST_ACCURACY*100:.0f}%), min_F1={min_f1*100:.1f}% (min {MIN_CLASS_F1*100:.0f}%)."
                )
                with self.lock:
                    self.state["last_train_status"] = "rejected"
                    self.state["last_train_msg"] = msg
                    self._save_state()
                return {"ok": False, "reason": msg, "accuracy": acc, "min_class_f1": min_f1, "per_class_f1": per_class_f1}

            if prev_acc is not None and self.latest_bin.exists() and acc < (float(prev_acc) - 0.03):
                msg = (
                    f"Rechazado: cayó más de 3% frente al modelo actual "
                    f"({acc*100:.1f}% vs {float(prev_acc)*100:.1f}%)."
                )
                with self.lock:
                    self.state["last_train_status"] = "rejected"
                    self.state["last_train_msg"] = msg
                    self._save_state()
                return {"ok": False, "reason": msg, "accuracy": acc, "min_class_f1": min_f1}

            new_ver = int(self.state.get("model_ver", 0)) + 1
            bin_bytes = self._pack_model_bin(new_ver, scaler, clf)
            ver_path = self.data_dir / f"model_v{new_ver}.bin"
            ver_path.write_bytes(bin_bytes)
            self.latest_bin.write_bytes(bin_bytes)

            with self.lock:
                self.state["model_ver"] = new_ver
                self.state["accuracy"] = round(acc, 4)
                self.state["min_class_f1"] = round(min_f1, 4)
                self.state["per_class_f1"] = per_class_f1
                self.state["total_windows"] = int(len(X))
                self.state["rows_at_last_train"] = total_rows
                self.state["last_train_ts"] = time.time()
                self.state["last_train_status"] = "ok"
                self.state["last_train_msg"] = (
                    f"Modelo v{new_ver} aprobado: Acc {acc*100:.1f}%, min F1 {min_f1*100:.1f}% ({len(bin_bytes)} B)."
                )
                self._save_state()

            return {
                "ok": True,
                "model_ver": new_ver,
                "accuracy": round(acc, 4),
                "min_class_f1": round(min_f1, 4),
                "per_class_f1": per_class_f1,
                "size_bytes": len(bin_bytes),
                "total_windows": int(len(X)),
                "message": self.state["last_train_msg"],
            }
        except Exception as exc:
            msg = f"Error entrenando: {exc}"
            with self.lock:
                self.state["last_train_status"] = "error"
                self.state["last_train_msg"] = msg
                self._save_state()
            return {"ok": False, "reason": msg}
        finally:
            with self.lock:
                self.is_training = False
