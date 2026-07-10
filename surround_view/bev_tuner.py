from __future__ import annotations

import argparse
import base64
import copy
import math
import sys

import cv2
import numpy as np

from .calibration import AutoCalibrator, CalibrationError, load_calibration, save_calibration
from .cli import load_images
from .composer import SurroundComposer
from .config import load_config
from .ui import UI_FONT, apply_ui_style


class BevTuner:
    def __init__(self, root, config, calibration, images):
        import tkinter as tk
        from tkinter import messagebox, ttk

        self.tk = tk
        self.ttk = ttk
        self.messagebox = messagebox
        self.root = root
        apply_ui_style(root)
        self.config = config
        self.calibration = copy.deepcopy(calibration)
        self.engine = AutoCalibrator(config)
        self.images = self.engine.prepare_images(images)
        self.original = {
            name: item.homography.copy() for name, item in self.calibration.cameras.items()
        }
        self.history: list[tuple[str, np.ndarray]] = []
        self.output_width, self.output_height = config.output.size
        self.scale = min(900 / self.output_width, 700 / self.output_height, 1.0)
        self.display_width = max(1, round(self.output_width * self.scale))
        self.display_height = max(1, round(self.output_height * self.scale))
        self.selected = tk.StringVar(value=config.camera_names[0])
        self.highlight = tk.BooleanVar(value=True)
        self.status = tk.StringVar(value="레이어 또는 모서리를 드래그하세요")
        self.photo = None
        self.drag = None
        self.warped: dict[str, np.ndarray] = {}
        self.weights: dict[str, np.ndarray] = {}

        root.title("BEV 카메라 정렬 미세 조정")
        root.geometry(f"{self.display_width + 340}x{max(760, self.display_height + 60)}")
        root.protocol("WM_DELETE_WINDOW", root.destroy)

        main = ttk.Frame(root, padding=8)
        main.pack(fill="both", expand=True)
        self.canvas = tk.Canvas(
            main,
            width=self.display_width,
            height=self.display_height,
            bg="black",
            highlightthickness=1,
            highlightbackground="#475569",
        )
        self.canvas.pack(side="left", anchor="n")
        self.canvas.bind("<ButtonPress-1>", self.on_press)
        self.canvas.bind("<B1-Motion>", self.on_drag)
        self.canvas.bind("<ButtonRelease-1>", self.on_release)
        self.canvas.bind("<MouseWheel>", self.on_wheel)
        self.canvas.bind("<Button-4>", lambda event: self.adjust_rotation(-0.25))
        self.canvas.bind("<Button-5>", lambda event: self.adjust_rotation(0.25))

        controls = ttk.Frame(main, padding=(12, 0, 0, 0), width=310)
        controls.pack(side="right", fill="both", expand=True)
        ttk.Label(controls, text="BEV 레이어 선택", font=(UI_FONT, 14, "bold")).pack(anchor="w")
        selector = ttk.Combobox(
            controls,
            textvariable=self.selected,
            values=list(config.camera_names),
            state="readonly",
            width=25,
        )
        selector.pack(fill="x", pady=(6, 4))
        selector.bind("<<ComboboxSelected>>", lambda _event: self.render())
        ttk.Checkbutton(
            controls,
            text="선택 레이어 55% 강조 (정렬용)",
            variable=self.highlight,
            command=self.render,
        ).pack(anchor="w", pady=(3, 4))
        self.info = ttk.Label(controls, text="", foreground="#2563eb")
        self.info.pack(anchor="w", pady=(0, 12))

        help_text = (
            "• 레이어 안쪽 드래그: 평행 이동\n"
            "• 노란 모서리 드래그: perspective 조정\n"
            "• 마우스 휠: 0.25° 회전\n"
            "• 바닥의 같은 선/격자만 맞추세요\n"
            "• 사람·차량·벽은 기준점으로 쓰지 마세요"
        )
        ttk.Label(controls, text=help_text, justify="left").pack(anchor="w", pady=(0, 12))

        move = ttk.LabelFrame(controls, text="1 px / 5 px 이동", padding=6)
        move.pack(fill="x", pady=4)
        ttk.Button(move, text="↑", command=lambda: self.translate(0, -1)).grid(row=0, column=1, padx=2, pady=2)
        ttk.Button(move, text="←", command=lambda: self.translate(-1, 0)).grid(row=1, column=0, padx=2, pady=2)
        ttk.Button(move, text="↓", command=lambda: self.translate(0, 1)).grid(row=1, column=1, padx=2, pady=2)
        ttk.Button(move, text="→", command=lambda: self.translate(1, 0)).grid(row=1, column=2, padx=2, pady=2)
        ttk.Button(move, text="← 5", command=lambda: self.translate(-5, 0)).grid(row=2, column=0, padx=2, pady=2)
        ttk.Button(move, text="↓ 5", command=lambda: self.translate(0, 5)).grid(row=2, column=1, padx=2, pady=2)
        ttk.Button(move, text="5 →", command=lambda: self.translate(5, 0)).grid(row=2, column=2, padx=2, pady=2)

        transform = ttk.LabelFrame(controls, text="회전 / 크기", padding=6)
        transform.pack(fill="x", pady=8)
        ttk.Button(transform, text="↺ 0.25°", command=lambda: self.adjust_rotation(-0.25)).grid(row=0, column=0, padx=3, pady=3)
        ttk.Button(transform, text="↻ 0.25°", command=lambda: self.adjust_rotation(0.25)).grid(row=0, column=1, padx=3, pady=3)
        ttk.Button(transform, text="- 0.5%", command=lambda: self.adjust_scale(0.995)).grid(row=1, column=0, padx=3, pady=3)
        ttk.Button(transform, text="+ 0.5%", command=lambda: self.adjust_scale(1.005)).grid(row=1, column=1, padx=3, pady=3)

        ttk.Button(controls, text="마지막 조작 취소", command=self.undo).pack(fill="x", pady=3)
        ttk.Button(controls, text="선택 카메라 자동값으로 복원", command=self.reset_selected).pack(fill="x", pady=3)
        ttk.Separator(controls).pack(fill="x", pady=10)
        ttk.Button(controls, text="저장하고 전체 Preview 갱신", command=self.save, style="Accent.TButton").pack(fill="x", ipady=7)
        ttk.Button(controls, text="저장하지 않고 닫기", command=root.destroy).pack(fill="x", pady=6)
        ttk.Label(controls, textvariable=self.status, wraplength=300, foreground="#047857").pack(anchor="w", pady=8)

        for name in config.camera_names:
            self.update_warp(name)
        self.render()

    def source_corners(self, name: str) -> np.ndarray:
        height, width = self.images[name].shape[:2]
        return np.float32([[0, 0], [width - 1, 0], [width - 1, height - 1], [0, height - 1]])

    def bev_corners(self, name: str) -> np.ndarray:
        homography = self.calibration.cameras[name].homography
        return cv2.perspectiveTransform(self.source_corners(name)[None, ...], homography)[0]

    def display_homography(self, name: str) -> np.ndarray:
        scale = np.array([[self.scale, 0, 0], [0, self.scale, 0], [0, 0, 1]], dtype=np.float64)
        return scale @ self.calibration.cameras[name].homography

    def update_warp(self, name: str):
        homography = self.display_homography(name)
        image = self.images[name]
        self.warped[name] = cv2.warpPerspective(
            image, homography, (self.display_width, self.display_height), flags=cv2.INTER_LINEAR
        )
        mask = cv2.warpPerspective(
            np.full(image.shape[:2], 255, np.uint8),
            homography,
            (self.display_width, self.display_height),
            flags=cv2.INTER_NEAREST,
        )
        padded = cv2.copyMakeBorder(mask, 1, 1, 1, 1, cv2.BORDER_CONSTANT, value=0)
        distance = cv2.distanceTransform(padded, cv2.DIST_L2, 3)[1:-1, 1:-1]
        self.weights[name] = np.minimum(distance / max(4.0, self.config.output.feather_px * self.scale), 1.0)

    def render(self):
        accumulator = np.zeros((self.display_height, self.display_width, 3), np.float32)
        total = np.zeros((self.display_height, self.display_width), np.float32)
        for name in self.config.camera_names:
            weight = self.weights[name]
            accumulator += self.warped[name].astype(np.float32) * weight[..., None]
            total += weight
        valid = total > 1e-5
        output = np.zeros_like(accumulator, np.uint8)
        output[valid] = np.clip(accumulator[valid] / total[valid, None], 0, 255).astype(np.uint8)
        name = self.selected.get()
        if self.highlight.get():
            alpha = (self.weights[name] * 0.55)[..., None]
            output = np.clip(
                output.astype(np.float32) * (1.0 - alpha)
                + self.warped[name].astype(np.float32) * alpha,
                0,
                255,
            ).astype(np.uint8)
        if len(self.config.output.car_mask) >= 3:
            polygon = np.rint(np.asarray(self.config.output.car_mask) * self.scale).astype(np.int32)
            cv2.fillPoly(output, [polygon], self.config.output.car_mask_color, cv2.LINE_AA)

        corners = np.rint(self.bev_corners(name) * self.scale).astype(np.int32)
        cv2.polylines(output, [corners], True, (0, 230, 255), 2, cv2.LINE_AA)
        for index, point in enumerate(corners):
            cv2.circle(output, tuple(point), 8, (0, 230, 255), -1, cv2.LINE_AA)
            cv2.putText(output, str(index + 1), (point[0] + 9, point[1] - 9), cv2.FONT_HERSHEY_SIMPLEX, 0.55, (0, 230, 255), 2)
        cv2.putText(output, f"SELECTED: {name}", (16, 30), cv2.FONT_HERSHEY_SIMPLEX, 0.7, (0, 230, 255), 2, cv2.LINE_AA)

        ok, encoded = cv2.imencode(".png", output)
        if ok:
            data = base64.b64encode(encoded.tobytes()).decode("ascii")
            self.photo = self.tk.PhotoImage(data=data)
            self.canvas.delete("all")
            self.canvas.create_image(0, 0, image=self.photo, anchor="nw")
        item = self.calibration.cameras[name]
        self.info.configure(text=f"현재 방식: {item.method} · 출력 {self.output_width}×{self.output_height}")

    def push_history(self):
        name = self.selected.get()
        self.history.append((name, self.calibration.cameras[name].homography.copy()))
        if len(self.history) > 50:
            self.history.pop(0)

    def apply_matrix(self, transform: np.ndarray):
        name = self.selected.get()
        homography = transform @ self.calibration.cameras[name].homography
        self.calibration.cameras[name].homography = homography / homography[2, 2]
        self.calibration.cameras[name].method = "bev_tuned"
        self.update_warp(name)
        self.render()

    def translate(self, dx: float, dy: float):
        self.push_history()
        self.apply_matrix(np.array([[1, 0, dx], [0, 1, dy], [0, 0, 1]], np.float64))

    def center_transform(self, angle_deg: float = 0.0, scale: float = 1.0) -> np.ndarray:
        center = self.bev_corners(self.selected.get()).mean(axis=0)
        angle = math.radians(angle_deg)
        cosine, sine = math.cos(angle) * scale, math.sin(angle) * scale
        return np.array(
            [
                [cosine, -sine, center[0] - cosine * center[0] + sine * center[1]],
                [sine, cosine, center[1] - sine * center[0] - cosine * center[1]],
                [0, 0, 1],
            ],
            np.float64,
        )

    def adjust_rotation(self, degrees: float):
        self.push_history()
        self.apply_matrix(self.center_transform(angle_deg=degrees))

    def adjust_scale(self, factor: float):
        self.push_history()
        self.apply_matrix(self.center_transform(scale=factor))

    def on_wheel(self, event):
        self.adjust_rotation(-0.25 if event.delta > 0 else 0.25)

    def on_press(self, event):
        name = self.selected.get()
        corners = self.bev_corners(name) * self.scale
        distances = np.linalg.norm(corners - np.array([event.x, event.y]), axis=1)
        corner = int(np.argmin(distances)) if float(distances.min()) < 16 else None
        self.drag = {
            "name": name,
            "start": (event.x, event.y),
            "homography": self.calibration.cameras[name].homography.copy(),
            "corners": self.bev_corners(name).copy(),
            "corner": corner,
        }

    def on_drag(self, event):
        if not self.drag:
            return
        name = self.drag["name"]
        dx = (event.x - self.drag["start"][0]) / self.scale
        dy = (event.y - self.drag["start"][1]) / self.scale
        if self.drag["corner"] is None:
            transform = np.array([[1, 0, dx], [0, 1, dy], [0, 0, 1]], np.float64)
            homography = transform @ self.drag["homography"]
        else:
            corners = self.drag["corners"].copy()
            corners[self.drag["corner"]] += (dx, dy)
            homography = cv2.getPerspectiveTransform(self.source_corners(name), corners.astype(np.float32))
        self.calibration.cameras[name].homography = homography / homography[2, 2]
        self.calibration.cameras[name].method = "bev_tuned"
        self.update_warp(name)
        self.render()

    def on_release(self, _event):
        if self.drag:
            self.history.append((self.drag["name"], self.drag["homography"]))
            self.drag = None

    def undo(self):
        if not self.history:
            self.status.set("취소할 조작이 없습니다")
            return
        name, homography = self.history.pop()
        self.selected.set(name)
        self.calibration.cameras[name].homography = homography
        self.update_warp(name)
        self.render()

    def reset_selected(self):
        name = self.selected.get()
        self.push_history()
        self.calibration.cameras[name].homography = self.original[name].copy()
        self.calibration.cameras[name].method = "automatic_restored"
        self.update_warp(name)
        self.render()

    def save(self):
        try:
            save_calibration(self.calibration, self.config.calibration_file)
            preview = SurroundComposer(
                self.config, self.calibration, self.engine.undistorter
            ).compose(self.images, already_undistorted=True)
            self.config.output.preview_path.parent.mkdir(parents=True, exist_ok=True)
            if not cv2.imwrite(str(self.config.output.preview_path), preview):
                raise OSError(f"preview 저장 실패: {self.config.output.preview_path}")
            self.status.set(f"저장 완료: {self.config.calibration_file}")
            self.messagebox.showinfo("저장 완료", "BEV homography와 전체 preview를 갱신했습니다.")
            self.root.destroy()
        except Exception as error:
            self.messagebox.showerror("저장 실패", str(error))


def tune_main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description="Interactively tune camera homographies directly on the BEV")
    parser.add_argument("--config", required=True)
    args = parser.parse_args(argv)
    try:
        config = load_config(args.config)
        calibration = load_calibration(config.calibration_file)
        images = load_images(config)
        import tkinter as tk

        root = tk.Tk()
        BevTuner(root, config, calibration, images)
        root.mainloop()
        return 0
    except (CalibrationError, OSError, ValueError, KeyError) as error:
        print(f"ERROR: BEV 편집 시작 실패: {error}", file=sys.stderr)
        return 2
    except Exception as error:
        print(f"ERROR: GUI 표시 실패: {error}. DISPLAY/python3-tk를 확인하세요.", file=sys.stderr)
        return 2


if __name__ == "__main__":
    raise SystemExit(tune_main())
