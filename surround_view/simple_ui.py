from __future__ import annotations

import argparse
import base64
import copy
import math
import os
from pathlib import Path
import queue
import subprocess
import sys
import threading

import cv2
import numpy as np
import yaml

from .calibration import load_calibration
from .config import load_config
from .ui import UI_FONT, apply_ui_style, default_config_path, executable_command


def default_layout(index: int, count: int) -> dict[str, float]:
    angle = -math.pi / 2 + 2 * math.pi * index / max(1, count)
    return {
        "x": round(0.5 + 0.40 * math.cos(angle), 3),
        "y": round(0.5 + 0.40 * math.sin(angle), 3),
        "yaw_deg": round(math.degrees(angle), 1),
    }


def resize_camera_rows(rows: list[dict], count: int) -> list[dict]:
    if count < 2:
        raise ValueError("카메라는 최소 2대가 필요합니다")
    result = copy.deepcopy(rows[:count])
    while len(result) < count:
        index = len(result)
        result.append(
            {
                "name": f"cam_{index}",
                "topic": f"/flir/cam_{index}/image_raw",
                "path": f"~/surround_capture/cam_{index}.png",
                "intrinsic": 0,
                "layout": default_layout(index, count),
            }
        )
    for index, camera in enumerate(result):
        camera.setdefault("intrinsic", 0)
        camera.setdefault("layout", default_layout(index, count))
    return result


def layout_neighbor_pairs(rows: list[dict]) -> list[list[str]]:
    def angle(camera: dict) -> float:
        layout = camera.get("layout") or {"x": 0.5, "y": 0.5}
        return math.atan2(float(layout["y"]) - 0.5, float(layout["x"]) - 0.5)

    ordered = sorted(rows, key=angle)
    return [
        [camera["name"], ordered[(index + 1) % len(ordered)]["name"]]
        for index, camera in enumerate(ordered)
    ]


def apply_simple_values(
    raw: dict,
    cameras: list[dict],
    inner_corners: tuple[int, int],
    square_size_m: float,
    pixels_per_meter: float,
    output_size: tuple[int, int],
) -> dict:
    if len(cameras) < 2:
        raise ValueError("카메라는 최소 2대가 필요합니다")
    names = [str(camera.get("name", "")).strip() for camera in cameras]
    if any(not name for name in names) or len(set(names)) != len(names):
        raise ValueError("카메라 이름은 비어 있지 않고 서로 달라야 합니다")
    if min(inner_corners) < 3 or square_size_m <= 0 or pixels_per_meter <= 0:
        raise ValueError("격자 수치가 올바르지 않습니다")
    width, height = output_size
    if width < 320 or height < 320:
        raise ValueError("출력 크기는 320 이상이어야 합니다")

    updated = copy.deepcopy(raw)
    common_intrinsic = 0 if updated.get("intrinsic_file") else None
    old_size = updated.get("output", {}).get("size", [width, height])
    normalized_cameras = []
    for index, camera in enumerate(cameras):
        item = copy.deepcopy(camera)
        item["name"] = names[index]
        item["topic"] = str(item.get("topic", "")).strip()
        item["path"] = str(item.get("path", "")).strip()
        # 실차의 동일 FLIR 모델은 제공된 txt의 Camera 0을 모두 공유한다.
        # intrinsic 파일이 없는 synthetic/offline 예제만 보정을 건너뛴다.
        item["intrinsic"] = common_intrinsic
        item.setdefault("layout", default_layout(index, len(cameras)))
        if not item["topic"] or not item["path"]:
            raise ValueError(f"{item['name']}의 topic/path가 비었습니다")
        normalized_cameras.append(item)
    updated["cameras"] = normalized_cameras

    grid = updated.setdefault("calibration", {}).setdefault("grid", {})
    grid["inner_corners"] = [int(inner_corners[0]), int(inner_corners[1])]
    grid["square_size_m"] = float(square_size_m)
    grid["pixels_per_meter"] = float(pixels_per_meter)
    grid.setdefault("orientation_marker", "red")
    step = square_size_m * pixels_per_meter
    grid["origin_px"] = [
        round((width - (inner_corners[0] - 1) * step) / 2),
        round((height - (inner_corners[1] - 1) * step) / 2),
    ]
    updated["calibration"]["manual_pairs"] = layout_neighbor_pairs(normalized_cameras)

    output = updated.setdefault("output", {})
    old_mask = output.get("car_mask", [])
    if old_mask and old_size[0] > 0 and old_size[1] > 0:
        output["car_mask"] = [
            [round(point[0] * width / old_size[0]), round(point[1] * height / old_size[1])]
            for point in old_mask
        ]
    output["size"] = [width, height]
    return updated


class SimpleCalibrationUI:
    CANVAS_SIZE = 620

    def __init__(self, root, config_path: Path):
        import tkinter as tk
        from tkinter import messagebox, ttk

        self.tk = tk
        self.ttk = ttk
        self.messagebox = messagebox
        self.root = root
        self.config_path = config_path
        self.events: queue.Queue = queue.Queue()
        self.process: subprocess.Popen | None = None
        self.running = False
        self.selected_index = 0
        self.dragging = False
        self.preview_photo = None
        self.realtime_process: subprocess.Popen | None = None

        apply_ui_style(root)
        root.title("FLIR Surround View · 간단 캘리브레이션")
        root.geometry("1280x850")
        root.minsize(1120, 760)
        root.protocol("WM_DELETE_WINDOW", self.close)

        self.raw = yaml.safe_load(config_path.read_text(encoding="utf-8")) or {}
        self.cameras = resize_camera_rows(self.raw.get("cameras", []), len(self.raw.get("cameras", [])))

        header = ttk.Frame(root, padding=(12, 10))
        header.pack(fill="x")
        ttk.Label(
            header,
            text="카메라를 대충 배치하고, 수치 넣고, 캘리브레이션 시작",
            font=(UI_FONT, 18, "bold"),
        ).pack(side="left")
        self.status = tk.StringVar(value="카메라 아이콘을 드래그하고 휠로 각도를 조정하세요")
        ttk.Label(header, textvariable=self.status, foreground="#1d4ed8").pack(side="right")

        body = ttk.Frame(root, padding=(12, 0, 12, 12))
        body.pack(fill="both", expand=True)
        left = ttk.Frame(body)
        right = ttk.Frame(body, width=570)
        left.pack(side="left", fill="both", expand=True)
        right.pack(side="right", fill="y", padx=(12, 0))

        ttk.Label(left, text="1. 차량 탑뷰에서 카메라 위치·각도", font=(UI_FONT, 13, "bold")).pack(anchor="w")
        self.canvas = tk.Canvas(
            left,
            width=self.CANVAS_SIZE,
            height=self.CANVAS_SIZE,
            bg="#182638",
            highlightthickness=1,
            highlightbackground="#64748b",
        )
        self.canvas.pack(anchor="center", pady=6)
        self.canvas.bind("<Button-1>", self.on_canvas_press)
        self.canvas.bind("<B1-Motion>", self.on_canvas_drag)
        self.canvas.bind("<ButtonRelease-1>", lambda _event: setattr(self, "dragging", False))
        self.canvas.bind("<MouseWheel>", self.on_mouse_wheel)
        self.canvas.bind("<Button-4>", lambda _event: self.rotate_selected(-5))
        self.canvas.bind("<Button-5>", lambda _event: self.rotate_selected(5))
        ttk.Label(
            left,
            text="드래그 = 위치 · 마우스 휠 = 각도 ±5° · 이 대략 배치로 자동 매칭 이웃을 정합니다",
            foreground="#475569",
        ).pack()

        camera_box = ttk.LabelFrame(right, text="2. 카메라", padding=10)
        camera_box.pack(fill="x")
        row = ttk.Frame(camera_box)
        row.pack(fill="x")
        ttk.Label(row, text="대수").pack(side="left")
        self.camera_count = tk.StringVar(value=str(len(self.cameras)))
        ttk.Spinbox(row, from_=2, to=16, width=5, textvariable=self.camera_count).pack(side="left", padx=5)
        ttk.Button(row, text="대수 적용", command=self.apply_camera_count).pack(side="left")
        self.camera_select = ttk.Combobox(row, state="readonly", width=20)
        self.camera_select.pack(side="right")
        self.camera_select.bind("<<ComboboxSelected>>", self.on_camera_select)

        fields = ttk.Frame(camera_box)
        fields.pack(fill="x", pady=(8, 0))
        self.name_var = tk.StringVar()
        self.topic_var = tk.StringVar()
        self.path_var = tk.StringVar()
        for index, (label, variable) in enumerate(
            (("이름", self.name_var), ("ROS topic", self.topic_var), ("저장 경로", self.path_var))
        ):
            ttk.Label(fields, text=label, width=9).grid(row=index, column=0, sticky="w", pady=3)
            ttk.Entry(fields, textvariable=variable, width=48).grid(row=index, column=1, sticky="ew", pady=3)
        fields.columnconfigure(1, weight=1)

        angle_row = ttk.Frame(camera_box)
        angle_row.pack(fill="x", pady=(6, 0))
        ttk.Label(angle_row, text="각도").pack(side="left")
        self.angle_var = tk.DoubleVar(value=0)
        self.angle_scale = ttk.Scale(
            angle_row,
            from_=-180,
            to=180,
            variable=self.angle_var,
            command=self.on_angle_scale,
        )
        self.angle_scale.pack(side="left", fill="x", expand=True, padx=7)
        self.angle_text = ttk.Label(angle_row, width=7)
        self.angle_text.pack(side="right")

        values = ttk.LabelFrame(right, text="3. 필요한 수치", padding=10)
        values.pack(fill="x", pady=10)
        grid_raw = self.raw.get("calibration", {}).get("grid", {})
        output_raw = self.raw.get("output", {})
        self.grid_x = tk.StringVar(value=str(grid_raw.get("inner_corners", [9, 6])[0]))
        self.grid_y = tk.StringVar(value=str(grid_raw.get("inner_corners", [9, 6])[1]))
        self.square_size = tk.StringVar(value=str(grid_raw.get("square_size_m", 0.4)))
        self.pixels_per_meter = tk.StringVar(value=str(grid_raw.get("pixels_per_meter", 160)))
        self.output_width = tk.StringVar(value=str(output_raw.get("size", [1024, 1024])[0]))
        self.output_height = tk.StringVar(value=str(output_raw.get("size", [1024, 1024])[1]))
        value_rows = (
            ("격자 내부점 가로", self.grid_x, "개"),
            ("격자 내부점 세로", self.grid_y, "개"),
            ("격자 한 칸", self.square_size, "m"),
            ("BEV 스케일", self.pixels_per_meter, "px/m"),
            ("출력 너비", self.output_width, "px"),
            ("출력 높이", self.output_height, "px"),
        )
        for index, (label, variable, unit) in enumerate(value_rows):
            column = 0 if index < 3 else 3
            row_index = index if index < 3 else index - 3
            ttk.Label(values, text=label).grid(row=row_index, column=column, sticky="w", padx=(0, 5), pady=3)
            ttk.Entry(values, textvariable=variable, width=9).grid(row=row_index, column=column + 1, pady=3)
            ttk.Label(values, text=unit).grid(row=row_index, column=column + 2, sticky="w", padx=(4, 14), pady=3)

        action = ttk.LabelFrame(right, text="4. 실행", padding=10)
        action.pack(fill="x")
        try:
            paths_exist = all(camera.path.is_file() for camera in load_config(self.config_path).cameras)
        except Exception:
            paths_exist = False
        self.capture_fresh = tk.BooleanVar(value=not paths_exist)
        ttk.Checkbutton(
            action,
            text="ROS topic에서 새 프레임 자동 촬영",
            variable=self.capture_fresh,
        ).pack(anchor="w")
        self.start_button = ttk.Button(
            action,
            text="캘리브레이션 시작",
            command=self.start_calibration,
            style="Accent.TButton",
        )
        self.start_button.pack(fill="x", pady=(8, 5), ipady=10)
        helper = ttk.Frame(action)
        helper.pack(fill="x")
        ttk.Button(helper, text="설정만 저장", command=self.save_config).pack(side="left")
        ttk.Button(helper, text="BEV 미세조정", command=self.open_bev_tuner).pack(side="left", padx=5)
        ttk.Button(helper, text="고급 화면", command=self.open_advanced).pack(side="left")
        self.runtime_button = ttk.Button(helper, text="실시간 시작", command=self.toggle_runtime)
        self.runtime_button.pack(side="right")

        self.log = tk.Text(
            right,
            height=10,
            bg="#0f172a",
            fg="#dbeafe",
            insertbackground="white",
            wrap="word",
            font=("DejaVu Sans Mono", 9),
        )
        self.log.pack(fill="both", expand=True, pady=(10, 0))
        self.log.tag_configure("error", foreground="#fca5a5")
        self.log.tag_configure("ok", foreground="#86efac")

        self.refresh_camera_selector()
        self.load_camera_fields()
        self.draw_layout()
        self.poll_after = root.after(100, self.poll_events)

    def append_log(self, line: str) -> None:
        tag = "error" if "FAIL" in line or "ERROR" in line else "ok" if "[OK]" in line else ""
        self.log.insert("end", line.rstrip() + "\n", tag)
        self.log.see("end")

    def refresh_camera_selector(self) -> None:
        self.camera_select["values"] = [
            f"{index + 1}. {camera['name']}" for index, camera in enumerate(self.cameras)
        ]
        self.selected_index = min(self.selected_index, len(self.cameras) - 1)
        self.camera_select.current(self.selected_index)

    def apply_camera_count(self) -> None:
        try:
            self.commit_camera_fields()
            self.cameras = resize_camera_rows(self.cameras, int(self.camera_count.get()))
            self.selected_index = min(self.selected_index, len(self.cameras) - 1)
            self.refresh_camera_selector()
            self.load_camera_fields()
            self.draw_layout()
        except ValueError as error:
            self.messagebox.showerror("대수 오류", str(error))

    def commit_camera_fields(self) -> None:
        camera = self.cameras[self.selected_index]
        camera["name"] = self.name_var.get().strip()
        camera["topic"] = self.topic_var.get().strip()
        camera["path"] = self.path_var.get().strip()
        camera["intrinsic"] = 0

    def load_camera_fields(self) -> None:
        camera = self.cameras[self.selected_index]
        self.name_var.set(camera.get("name", ""))
        self.topic_var.set(camera.get("topic", ""))
        self.path_var.set(camera.get("path", ""))
        layout = camera.setdefault("layout", default_layout(self.selected_index, len(self.cameras)))
        self.angle_var.set(float(layout.get("yaw_deg", 0)))
        self.angle_text.configure(text=f"{self.angle_var.get():.0f}°")

    def on_camera_select(self, _event=None) -> None:
        self.commit_camera_fields()
        self.selected_index = self.camera_select.current()
        self.load_camera_fields()
        self.draw_layout()

    def on_angle_scale(self, value: str) -> None:
        angle = float(value)
        self.cameras[self.selected_index]["layout"]["yaw_deg"] = round(angle, 1)
        self.angle_text.configure(text=f"{angle:.0f}°")
        self.draw_layout()

    def rotate_selected(self, amount: float) -> None:
        layout = self.cameras[self.selected_index]["layout"]
        angle = ((float(layout.get("yaw_deg", 0)) + amount + 180) % 360) - 180
        layout["yaw_deg"] = angle
        self.angle_var.set(angle)
        self.angle_text.configure(text=f"{angle:.0f}°")
        self.draw_layout()

    def canvas_point(self, camera: dict) -> tuple[float, float]:
        layout = camera["layout"]
        margin = 45
        span = self.CANVAS_SIZE - margin * 2
        return margin + float(layout["x"]) * span, margin + float(layout["y"]) * span

    def draw_layout(self) -> None:
        canvas = self.canvas
        canvas.delete("all")
        size = self.CANVAS_SIZE
        canvas.create_rectangle(0, 0, size, size, fill="#182638", outline="")
        canvas.create_rectangle(230, 180, 390, 440, fill="#cbd5e1", outline="#f8fafc", width=3)
        canvas.create_rectangle(255, 225, 365, 390, fill="#334155", outline="")
        canvas.create_text(310, 310, text="차량", fill="white", font=(UI_FONT, 16, "bold"))
        for index, camera in enumerate(self.cameras):
            x, y = self.canvas_point(camera)
            angle = math.radians(float(camera["layout"].get("yaw_deg", 0)))
            forward = np.array([math.cos(angle), math.sin(angle)])
            left = np.array([math.cos(angle - 0.48), math.sin(angle - 0.48)])
            right = np.array([math.cos(angle + 0.48), math.sin(angle + 0.48)])
            points = [x, y, x + left[0] * 90, y + left[1] * 90, x + right[0] * 90, y + right[1] * 90]
            canvas.create_polygon(points, fill="#164e63", outline="#38bdf8", stipple="gray50")
            selected = index == self.selected_index
            canvas.create_oval(
                x - 17,
                y - 17,
                x + 17,
                y + 17,
                fill="#f59e0b" if selected else "#0f172a",
                outline="white",
                width=3,
            )
            canvas.create_line(
                x,
                y,
                x + forward[0] * 45,
                y + forward[1] * 45,
                fill="#fbbf24" if selected else "#7dd3fc",
                width=4,
                arrow="last",
            )
            canvas.create_text(
                x,
                y - 28,
                text=camera.get("name", f"cam_{index}"),
                fill="#fef3c7" if selected else "#e0f2fe",
                font=(UI_FONT, 10, "bold"),
            )

    def nearest_camera(self, x: float, y: float) -> int | None:
        distances = [math.hypot(x - self.canvas_point(camera)[0], y - self.canvas_point(camera)[1]) for camera in self.cameras]
        index = min(range(len(distances)), key=distances.__getitem__)
        return index if distances[index] < 35 else None

    def on_canvas_press(self, event) -> None:
        index = self.nearest_camera(event.x, event.y)
        if index is not None:
            self.commit_camera_fields()
            self.selected_index = index
            self.refresh_camera_selector()
            self.load_camera_fields()
            self.dragging = True
            self.draw_layout()

    def on_canvas_drag(self, event) -> None:
        if not self.dragging:
            return
        margin = 45
        span = self.CANVAS_SIZE - margin * 2
        layout = self.cameras[self.selected_index]["layout"]
        layout["x"] = round(min(1.0, max(0.0, (event.x - margin) / span)), 3)
        layout["y"] = round(min(1.0, max(0.0, (event.y - margin) / span)), 3)
        self.draw_layout()

    def on_mouse_wheel(self, event) -> None:
        self.rotate_selected(-5 if event.delta > 0 else 5)

    def config_payload(self) -> dict:
        self.commit_camera_fields()
        return apply_simple_values(
            self.raw,
            self.cameras,
            (int(self.grid_x.get()), int(self.grid_y.get())),
            float(self.square_size.get()),
            float(self.pixels_per_meter.get()),
            (int(self.output_width.get()), int(self.output_height.get())),
        )

    def save_config(self, notify: bool = True) -> bool:
        try:
            payload = self.config_payload()
            temporary = self.config_path.with_suffix(".yaml.tmp")
            temporary.parent.mkdir(parents=True, exist_ok=True)
            with temporary.open("w", encoding="utf-8") as stream:
                yaml.safe_dump(payload, stream, allow_unicode=True, sort_keys=False)
            os.replace(temporary, self.config_path)
            self.raw = payload
            if notify:
                self.status.set("설정 저장 완료")
            return True
        except (ValueError, OSError) as error:
            self.messagebox.showerror("설정 오류", str(error))
            return False

    def start_calibration(self) -> None:
        if self.running or not self.save_config(notify=False):
            return
        stages: list[tuple[str, str, list[str]]] = []
        if self.capture_fresh.get():
            stages.append(("ROS 동기 촬영", "surround-capture", ["--config", str(self.config_path)]))
        stages.append(
            (
                "자동 calibration",
                "surround-calibrate",
                ["--config", str(self.config_path), "--no-gui"],
            )
        )
        self.running = True
        self.start_button.configure(state="disabled")
        self.log.delete("1.0", "end")
        self.status.set("자동 처리 중…")

        def worker() -> None:
            try:
                for label, executable, arguments in stages:
                    self.events.put(("log", f"▶ {label}"))
                    command = executable_command(executable, *arguments)
                    self.process = subprocess.Popen(
                        command,
                        stdout=subprocess.PIPE,
                        stderr=subprocess.STDOUT,
                        text=True,
                        bufsize=1,
                    )
                    assert self.process.stdout is not None
                    for line in self.process.stdout:
                        self.events.put(("log", line))
                    code = self.process.wait()
                    if code != 0:
                        self.events.put(("done", False, label))
                        return
                self.events.put(("done", True, "완료"))
            except Exception as error:
                self.events.put(("exception", str(error)))

        threading.Thread(target=worker, daemon=True).start()

    def poll_events(self) -> None:
        try:
            while True:
                event = self.events.get_nowait()
                if event[0] == "log":
                    self.append_log(event[1])
                elif event[0] == "done":
                    self.running = False
                    self.start_button.configure(state="normal")
                    if event[1]:
                        self.status.set("캘리브레이션 완료")
                        self.append_log("[OK] 촬영→자동 보정→BEV preview 완료")
                        self.show_result_preview()
                    else:
                        self.status.set(f"{event[2]} 실패 · 아래 조치 확인")
                        self.messagebox.showerror("실패", "아래 로그의 원인과 조치를 확인하세요")
                elif event[0] == "exception":
                    self.running = False
                    self.start_button.configure(state="normal")
                    self.status.set("실행 실패")
                    self.append_log(f"ERROR: {event[1]}")
        except queue.Empty:
            pass
        self.poll_after = self.root.after(100, self.poll_events)

    def show_result_preview(self) -> None:
        try:
            config = load_config(self.config_path)
            image = cv2.imread(str(config.output.preview_path), cv2.IMREAD_COLOR)
            if image is None:
                return
            scale = min(900 / image.shape[1], 700 / image.shape[0], 1.0)
            image = cv2.resize(image, None, fx=scale, fy=scale, interpolation=cv2.INTER_AREA)
            ok, encoded = cv2.imencode(".png", image)
            if not ok:
                return
            window = self.tk.Toplevel(self.root)
            window.title("캘리브레이션 완료 · BEV Preview")
            data = base64.b64encode(encoded.tobytes()).decode("ascii")
            photo = self.tk.PhotoImage(data=data)
            window._photo = photo
            self.ttk.Label(window, image=photo).pack(padx=8, pady=8)
            self.ttk.Label(
                window,
                text="선이 맞으면 끝. 조금 어긋난 부분만 있으면 'BEV 미세조정'을 누르세요.",
            ).pack(pady=(0, 8))
        except Exception as error:
            self.append_log(f"[WARN] preview 표시 실패: {error}")

    def open_bev_tuner(self) -> None:
        if not self.save_config(notify=False):
            return
        try:
            load_calibration(load_config(self.config_path).calibration_file)
            subprocess.Popen(executable_command("surround-bev-tune", "--config", str(self.config_path)))
        except Exception as error:
            self.messagebox.showerror("보정 필요", f"먼저 캘리브레이션을 완료하세요\n{error}")

    def open_advanced(self) -> None:
        if self.save_config(notify=False):
            try:
                subprocess.Popen(
                    executable_command("surround-advanced-ui", "--config", str(self.config_path))
                )
            except Exception as error:
                self.messagebox.showerror("고급 화면 실패", str(error))

    def toggle_runtime(self) -> None:
        if self.realtime_process and self.realtime_process.poll() is None:
            self.realtime_process.terminate()
            self.runtime_button.configure(text="실시간 시작")
            self.status.set("실시간 정지")
            return
        if not self.save_config(notify=False):
            return
        try:
            config = load_config(self.config_path)
            load_calibration(config.calibration_file)
            self.realtime_process = subprocess.Popen(
                executable_command(
                    "surround-ros", "--ros-args", "-p", f"config:={self.config_path}"
                )
            )
            self.runtime_button.configure(text="실시간 정지")
            self.status.set(f"실시간 실행 중 → {config.output.topic}")
        except Exception as error:
            self.messagebox.showerror("실시간 시작 실패", str(error))

    def close(self) -> None:
        if getattr(self, "poll_after", None):
            try:
                self.root.after_cancel(self.poll_after)
            except Exception:
                pass
        if self.process and self.process.poll() is None:
            self.process.terminate()
        if self.realtime_process and self.realtime_process.poll() is None:
            self.realtime_process.terminate()
        self.root.destroy()


def simple_ui_main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description="Simple one-click surround-view calibration UI")
    parser.add_argument("--config")
    args = parser.parse_args(argv)
    config_path = Path(args.config).expanduser().resolve() if args.config else default_config_path()
    if not config_path.is_file():
        print(f"ERROR: config 없음: {config_path}\n먼저 scripts/install_vehicle.sh를 실행하세요", file=sys.stderr)
        return 2
    try:
        import tkinter as tk

        root = tk.Tk()
        SimpleCalibrationUI(root, config_path)
        root.mainloop()
        return 0
    except Exception as error:
        print(f"ERROR: 간단 UI 시작 실패: {error}", file=sys.stderr)
        return 2


if __name__ == "__main__":
    raise SystemExit(simple_ui_main())
