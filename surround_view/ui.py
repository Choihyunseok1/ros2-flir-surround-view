from __future__ import annotations

import argparse
import base64
import math
import os
from pathlib import Path
import queue
import shutil
import subprocess
import sys
import threading
import time

import cv2
import yaml

from .calibration import load_calibration
from .config import load_config


# Ubuntu 22.04/Tk 기본 설치에서도 한글 글리프를 제공하는 X11 폰트 별칭이다.
# 별도 폰트 패키지가 없어도 차량 PC에서 UI가 네모(□)로 표시되지 않는다.
UI_FONT = "gothic"


def apply_ui_style(root):
    from tkinter import ttk

    root.option_add("*Font", (UI_FONT, 10))
    style = ttk.Style(root)
    if "clam" in style.theme_names():
        style.theme_use("clam")
    style.configure("TButton", padding=(8, 6))
    style.configure("Accent.TButton", foreground="white", background="#2563eb")
    style.map("Accent.TButton", background=[("active", "#1d4ed8")])
    style.configure("Treeview", rowheight=25)
    style.configure("Treeview.Heading", font=(UI_FONT, 10, "bold"))
    style.configure("TLabelframe.Label", font=(UI_FONT, 10, "bold"))
    return style


def default_config_path() -> Path:
    candidates = [
        Path("~/.config/surround_view/config/vehicle.yaml").expanduser(),
        Path.cwd() / "config" / "vehicle.yaml",
        Path(__file__).parents[1] / "config" / "vehicle.yaml",
    ]
    for candidate in candidates:
        if candidate.is_file():
            return candidate.resolve()
    return candidates[0]


def executable_command(name: str, *arguments: str) -> list[str]:
    direct = shutil.which(name)
    if direct:
        return [direct, *arguments]
    ros2 = shutil.which("ros2")
    if ros2:
        return [ros2, "run", "surround_view", name, *arguments]
    raise RuntimeError(
        f"'{name}' 실행 파일을 찾지 못했습니다. scripts/install_vehicle.sh를 실행하고 ROS workspace를 source하세요."
    )


class SettingsDialog:
    def __init__(self, parent, config_path: Path, on_saved):
        import tkinter as tk
        from tkinter import messagebox, ttk

        self.tk = tk
        self.messagebox = messagebox
        self.config_path = config_path
        self.on_saved = on_saved
        self.raw = yaml.safe_load(config_path.read_text(encoding="utf-8")) or {}
        self.window = tk.Toplevel(parent)
        self.window.title("카메라 간편 설정")
        self.window.geometry("1100x650")
        self.window.transient(parent)

        output = self.raw.setdefault("output", {})
        size = output.get("size", [1280, 1280])
        top = ttk.Frame(self.window, padding=10)
        top.pack(fill="x")
        ttk.Label(top, text="출력 너비").pack(side="left")
        self.width = tk.StringVar(value=str(size[0]))
        ttk.Entry(top, textvariable=self.width, width=8).pack(side="left", padx=(5, 16))
        ttk.Label(top, text="출력 높이").pack(side="left")
        self.height = tk.StringVar(value=str(size[1]))
        ttk.Entry(top, textvariable=self.height, width=8).pack(side="left", padx=5)
        ttk.Label(top, text="모든 FLIR에 제공된 Camera 0 intrinsic을 공통 적용", foreground="#2563eb").pack(side="right")

        container = ttk.Frame(self.window)
        container.pack(fill="both", expand=True, padx=10)
        self.canvas = tk.Canvas(container, highlightthickness=0)
        scroll = ttk.Scrollbar(container, orient="vertical", command=self.canvas.yview)
        self.rows_frame = ttk.Frame(self.canvas)
        self.rows_frame.bind("<Configure>", lambda _event: self.canvas.configure(scrollregion=self.canvas.bbox("all")))
        self.canvas.create_window((0, 0), window=self.rows_frame, anchor="nw")
        self.canvas.configure(yscrollcommand=scroll.set)
        self.canvas.pack(side="left", fill="both", expand=True)
        scroll.pack(side="right", fill="y")
        for column, text, width in ((0, "이름", 18), (1, "ROS Image topic", 34), (2, "촬영 이미지 경로", 48)):
            ttk.Label(self.rows_frame, text=text, font=(UI_FONT, 10, "bold")).grid(row=0, column=column, padx=4, pady=5, sticky="w")
        self.rows = []
        for camera in self.raw.get("cameras", []):
            self.add_row(camera)

        bottom = ttk.Frame(self.window, padding=10)
        bottom.pack(fill="x")
        ttk.Button(bottom, text="+ 카메라 추가", command=lambda: self.add_row()).pack(side="left")
        ttk.Button(bottom, text="마지막 카메라 삭제", command=self.remove_last).pack(side="left", padx=8)
        ttk.Button(bottom, text="저장", command=self.save).pack(side="right")
        ttk.Button(bottom, text="취소", command=self.window.destroy).pack(side="right", padx=8)

    def add_row(self, camera=None):
        from tkinter import ttk

        camera = camera or {}
        index = len(self.rows)
        name = self.tk.StringVar(value=str(camera.get("name", f"cam_{index}")))
        topic = self.tk.StringVar(value=str(camera.get("topic", f"/flir/cam_{index}/image_raw")))
        path = self.tk.StringVar(value=str(camera.get("path", f"~/surround_capture/cam_{index}.png")))
        for column, variable, width in ((0, name, 18), (1, topic, 34), (2, path, 48)):
            ttk.Entry(self.rows_frame, textvariable=variable, width=width).grid(
                row=index + 1, column=column, padx=4, pady=4, sticky="ew"
            )
        self.rows.append((name, topic, path))

    def remove_last(self):
        if len(self.rows) <= 2:
            self.messagebox.showwarning("삭제 불가", "카메라는 최소 2대가 필요합니다.")
            return
        row_number = len(self.rows)
        for widget in self.rows_frame.grid_slaves(row=row_number):
            widget.destroy()
        self.rows.pop()

    def save(self):
        names = [row[0].get().strip() for row in self.rows]
        if any(not name for name in names) or len(set(names)) != len(names):
            self.messagebox.showerror("설정 오류", "카메라 이름은 비어 있지 않고 서로 달라야 합니다.")
            return
        try:
            width, height = int(self.width.get()), int(self.height.get())
            if width < 320 or height < 320:
                raise ValueError
        except ValueError:
            self.messagebox.showerror("설정 오류", "출력 크기는 320 이상의 정수여야 합니다.")
            return
        old_size = self.raw.get("output", {}).get("size", [width, height])
        previous = {camera.get("name"): camera for camera in self.raw.get("cameras", [])}
        cameras = []
        for index, (name, topic, path) in enumerate(self.rows):
            camera_name = name.get().strip()
            camera = {
                "name": camera_name,
                "topic": topic.get().strip(),
                "path": path.get().strip(),
                "intrinsic": 0,
            }
            if camera_name in previous and previous[camera_name].get("layout"):
                camera["layout"] = previous[camera_name]["layout"]
            else:
                angle = -math.pi / 2 + 2 * math.pi * index / len(self.rows)
                camera["layout"] = {
                    "x": round(0.5 + 0.4 * math.cos(angle), 3),
                    "y": round(0.5 + 0.4 * math.sin(angle), 3),
                    "yaw_deg": round(math.degrees(angle), 1),
                }
            cameras.append(camera)
        self.raw["cameras"] = cameras
        output = self.raw.setdefault("output", {})
        old_mask = output.get("car_mask", [])
        if old_mask and old_size[0] > 0 and old_size[1] > 0:
            output["car_mask"] = [
                [round(point[0] * width / old_size[0]), round(point[1] * height / old_size[1])]
                for point in old_mask
            ]
        output["size"] = [width, height]
        calibration = self.raw.setdefault("calibration", {})
        grid = calibration.setdefault("grid", {})
        columns, rows = grid.get("inner_corners", [9, 6])
        step = float(grid.get("square_size_m", 0.4)) * float(grid.get("pixels_per_meter", 160))
        grid["origin_px"] = [
            round((width - (columns - 1) * step) / 2),
            round((height - (rows - 1) * step) / 2),
        ]
        calibration["manual_pairs"] = [
            [names[index], names[(index + 1) % len(names)]] for index in range(len(names))
        ]
        temporary = self.config_path.with_suffix(".yaml.tmp")
        temporary.parent.mkdir(parents=True, exist_ok=True)
        with temporary.open("w", encoding="utf-8") as stream:
            yaml.safe_dump(self.raw, stream, allow_unicode=True, sort_keys=False)
        os.replace(temporary, self.config_path)
        self.window.destroy()
        self.on_saved()


class CameraOverviewDialog:
    def __init__(self, parent, config):
        import tkinter as tk
        from tkinter import ttk

        self.photos = []
        window = tk.Toplevel(parent)
        self.window = window
        window.title(f"전체 카메라 확인 · {len(config.cameras)}대")
        window.geometry("1180x820")
        window.transient(parent)
        window._dialog = self
        outer = ttk.Frame(window, padding=8)
        outer.pack(fill="both", expand=True)
        canvas = tk.Canvas(outer, highlightthickness=0)
        scrollbar = ttk.Scrollbar(outer, orient="vertical", command=canvas.yview)
        content = ttk.Frame(canvas)
        content.bind("<Configure>", lambda _event: canvas.configure(scrollregion=canvas.bbox("all")))
        canvas.create_window((0, 0), window=content, anchor="nw")
        canvas.configure(yscrollcommand=scrollbar.set)
        canvas.pack(side="left", fill="both", expand=True)
        scrollbar.pack(side="right", fill="y")

        methods = {}
        try:
            if config.calibration_file.is_file():
                methods = load_calibration(config.calibration_file).cameras
        except Exception:
            methods = {}
        for index, camera in enumerate(config.cameras):
            card = ttk.LabelFrame(content, text=f"{index + 1}. {camera.name}", padding=6)
            card.grid(row=index // 3, column=index % 3, padx=6, pady=6, sticky="nsew")
            image = cv2.imread(str(camera.path), cv2.IMREAD_COLOR)
            if image is None:
                preview = ttk.Label(card, text="촬영 영상 없음\n'1. 카메라 촬영'을 실행하세요", anchor="center", width=38)
            else:
                scale = min(330 / image.shape[1], 205 / image.shape[0], 1.0)
                image = cv2.resize(image, None, fx=scale, fy=scale, interpolation=cv2.INTER_AREA)
                ok, encoded = cv2.imencode(".png", image)
                if ok:
                    data = base64.b64encode(encoded.tobytes()).decode("ascii")
                    photo = tk.PhotoImage(data=data)
                    self.photos.append(photo)
                    preview = ttk.Label(card, image=photo)
                else:
                    preview = ttk.Label(card, text="preview 변환 실패")
            preview.pack()
            item = methods.get(camera.name)
            method = item.method if item else "미보정"
            layout = (
                f"layout: x={camera.layout[0]:.2f}, y={camera.layout[1]:.2f}, yaw={camera.layout[2]:.0f}°"
                if camera.layout
                else "layout: 미지정"
            )
            ttk.Label(
                card,
                text=(
                    f"topic: {camera.topic}\npath: {camera.path}\n{layout}\n"
                    f"intrinsic: {camera.intrinsic} · calibration: {method}"
                ),
                justify="left",
                wraplength=330,
            ).pack(anchor="w", pady=(5, 0))


class SurroundUI:
    def __init__(self, root, config_path: Path):
        import tkinter as tk
        from tkinter import messagebox, ttk

        self.tk = tk
        self.ttk = ttk
        self.messagebox = messagebox
        self.root = root
        apply_ui_style(root)
        self.config_path = config_path
        self.events: queue.Queue = queue.Queue()
        self.task: subprocess.Popen | None = None
        self.task_running = False
        self.realtime: subprocess.Popen | None = None
        self.preview_context = None
        self.preview_node = None
        self.preview_stop = threading.Event()
        self.preview_photo = None

        root.title("FLIR 주차 Surround View")
        root.geometry("1280x860")
        root.minsize(980, 700)
        root.protocol("WM_DELETE_WINDOW", self.close)

        header = ttk.Frame(root, padding=10)
        header.pack(fill="x")
        ttk.Label(header, text="FLIR 주차 Surround View", font=(UI_FONT, 18, "bold")).pack(side="left")
        self.state_text = tk.StringVar(value="준비 중")
        ttk.Label(header, textvariable=self.state_text, foreground="#1d4ed8", font=(UI_FONT, 11, "bold")).pack(side="right")

        path_row = ttk.Frame(root, padding=(10, 0, 10, 8))
        path_row.pack(fill="x")
        ttk.Label(path_row, text="설정:").pack(side="left")
        self.path_text = tk.StringVar(value=str(config_path))
        ttk.Entry(path_row, textvariable=self.path_text).pack(side="left", fill="x", expand=True, padx=6)
        ttk.Button(path_row, text="불러오기", command=self.change_config).pack(side="left")
        ttk.Button(path_row, text="간편 설정", command=self.open_settings).pack(side="left", padx=(6, 0))
        ttk.Button(path_row, text="전체 카메라 화면 확인", command=self.open_overview).pack(side="left", padx=(6, 0))

        steps = ttk.Frame(root, padding=(10, 0, 10, 10))
        steps.pack(fill="x")
        self.action_buttons = []
        for text, command in (
            ("1. 카메라 촬영", self.capture),
            ("2. 자동 보정", self.calibrate),
            ("3. 실시간 시작", self.start_realtime),
        ):
            button = ttk.Button(steps, text=text, command=command)
            button.pack(side="left", fill="x", expand=True, padx=4, ipady=9)
            self.action_buttons.append(button)
        ttk.Button(steps, text="실시간 정지", command=self.stop_realtime).pack(side="left", padx=4, ipady=9)

        tools = ttk.Frame(root, padding=(10, 0, 10, 10))
        tools.pack(fill="x")
        ttk.Button(tools, text="전체 진단", command=self.doctor).pack(side="left")
        ttk.Button(tools, text="Offline 합성", command=self.offline).pack(side="left", padx=6)
        ttk.Button(tools, text="BEV에서 카메라 맞추기", command=self.bev_tune).pack(side="left", padx=6)
        ttk.Button(tools, text="자동 실패 시 최소 수동 보정", command=self.manual_calibrate).pack(side="left", padx=6)
        ttk.Label(tools, text="어긋난 카메라:").pack(side="left", padx=(20, 3))
        self.source_name = tk.StringVar()
        self.reference_name = tk.StringVar()
        self.source_box = ttk.Combobox(tools, textvariable=self.source_name, width=13, state="readonly")
        self.reference_box = ttk.Combobox(tools, textvariable=self.reference_name, width=13, state="readonly")
        self.source_box.pack(side="left")
        ttk.Label(tools, text="→ 기준").pack(side="left", padx=3)
        self.reference_box.pack(side="left")
        ttk.Button(tools, text="이 부분만 수정", command=self.refine).pack(side="left", padx=6)

        pane = ttk.Panedwindow(root, orient="horizontal")
        pane.pack(fill="both", expand=True, padx=10)
        left = ttk.Frame(pane)
        right = ttk.Frame(pane)
        pane.add(left, weight=2)
        pane.add(right, weight=3)

        ttk.Label(left, text="카메라 상태", font=(UI_FONT, 11, "bold")).pack(anchor="w")
        self.camera_tree = ttk.Treeview(left, columns=("topic", "image", "cal"), show="headings", height=9)
        for column, text, width in (("topic", "카메라 / topic", 260), ("image", "촬영", 55), ("cal", "보정 방식", 110)):
            self.camera_tree.heading(column, text=text)
            self.camera_tree.column(column, width=width, stretch=column == "topic")
        self.camera_tree.pack(fill="x", pady=(4, 10))
        ttk.Label(left, text="작업 로그 (실패 시 원인과 조치)", font=(UI_FONT, 11, "bold")).pack(anchor="w")
        self.log = tk.Text(left, height=20, wrap="word", bg="#101827", fg="#e5e7eb", insertbackground="white")
        self.log.pack(fill="both", expand=True, pady=(4, 0))
        self.log.tag_configure("error", foreground="#fca5a5")
        self.log.tag_configure("ok", foreground="#86efac")

        ttk.Label(right, text="합성 Preview", font=(UI_FONT, 11, "bold")).pack(anchor="w")
        self.preview = ttk.Label(right, text="촬영·보정 후 preview가 여기에 표시됩니다.", anchor="center")
        self.preview.pack(fill="both", expand=True, pady=(4, 0))

        self.reload_config()
        self.poll_after = self.root.after(100, self.poll_events)

    def append_log(self, text: str):
        tag = "error" if "FAIL" in text or "ERROR" in text else "ok" if "[OK]" in text else ""
        self.log.insert("end", text.rstrip() + "\n", tag)
        self.log.see("end")

    def change_config(self):
        path = Path(self.path_text.get()).expanduser()
        if not path.is_file():
            self.messagebox.showerror("설정 없음", f"파일을 찾을 수 없습니다:\n{path}")
            return
        self.config_path = path.resolve()
        self.reload_config()

    def reload_config(self):
        try:
            self.config = load_config(self.config_path)
            self.path_text.set(str(self.config_path))
            names = list(self.config.camera_names)
            self.source_box["values"] = names
            self.reference_box["values"] = names
            if names:
                self.source_name.set(names[0])
                self.reference_name.set(names[1] if len(names) > 1 else names[0])
            self.refresh_status()
            self.load_preview()
            self.state_text.set(f"준비됨 · 카메라 {len(names)}대")
        except Exception as error:
            self.state_text.set("설정 오류")
            self.append_log(f"[FAIL] config: {error}")
            self.messagebox.showerror("설정 오류", str(error))

    def refresh_status(self):
        for item in self.camera_tree.get_children():
            self.camera_tree.delete(item)
        calibrated = {}
        self.calibration_ready = False
        if self.config.calibration_file.is_file():
            try:
                loaded = load_calibration(self.config.calibration_file)
                if (
                    tuple(loaded.output_size) == tuple(self.config.output.size)
                    and set(self.config.camera_names).issubset(loaded.cameras)
                ):
                    calibrated = loaded.cameras
                    self.calibration_ready = True
            except Exception:
                calibrated = {}
        for camera in self.config.cameras:
            self.camera_tree.insert(
                "",
                "end",
                values=(
                    f"{camera.name}  {camera.topic}",
                    "있음" if camera.path.is_file() else "없음",
                    calibrated[camera.name].method if camera.name in calibrated else "필요",
                ),
            )

    def open_settings(self):
        SettingsDialog(self.root, self.config_path, self.reload_config)

    def open_overview(self):
        CameraOverviewDialog(self.root, self.config)

    def run_task(self, label: str, executable: str, arguments: list[str], on_success=None):
        if self.task_running or (self.task and self.task.poll() is None):
            self.messagebox.showwarning("작업 중", "현재 작업이 끝난 뒤 다시 시도하세요.")
            return
        try:
            command = executable_command(executable, *arguments)
        except RuntimeError as error:
            self.messagebox.showerror("실행 불가", str(error))
            return
        self.append_log(f"\n▶ {label}")
        self.state_text.set(f"작업 중 · {label}")
        self.task_running = True

        def worker():
            try:
                self.task = subprocess.Popen(
                    command,
                    stdout=subprocess.PIPE,
                    stderr=subprocess.STDOUT,
                    text=True,
                    bufsize=1,
                )
                assert self.task.stdout is not None
                for line in self.task.stdout:
                    self.events.put(("log", line))
                code = self.task.wait()
                self.events.put(("done", label, code, on_success))
            except Exception as error:
                self.events.put(("exception", label, str(error)))

        threading.Thread(target=worker, daemon=True).start()

    def poll_events(self):
        try:
            while True:
                event = self.events.get_nowait()
                if event[0] == "log":
                    self.append_log(event[1])
                elif event[0] == "done":
                    _, label, code, callback = event
                    self.task_running = False
                    self.state_text.set("완료" if code == 0 else "실패 · 로그의 조치 확인")
                    if code == 0:
                        self.append_log(f"[OK] {label} 완료")
                        self.refresh_status()
                        self.load_preview()
                        if callback:
                            callback()
                    else:
                        self.messagebox.showerror("작업 실패", "로그의 [FAIL]/ERROR와 '조치:' 내용을 확인하세요.")
                elif event[0] == "exception":
                    self.task_running = False
                    self.state_text.set("실행 오류")
                    self.append_log(f"[FAIL] {event[1]}: {event[2]}")
                elif event[0] == "realtime_done":
                    self.stop_live_preview()
                    self.state_text.set("실시간 정지")
                    self.append_log(f"실시간 프로세스 종료(code={event[1]})")
                elif event[0] == "live_preview":
                    self.display_image(event[1])
        except queue.Empty:
            pass
        self.poll_after = self.root.after(100, self.poll_events)

    def capture(self):
        self.run_task("동기 카메라 촬영", "surround-capture", ["--config", str(self.config_path)])

    def calibrate(self):
        self.run_task("자동 calibration", "surround-calibrate", ["--config", str(self.config_path), "--no-gui"])

    def manual_calibrate(self):
        self.run_task("최소 수동 calibration", "surround-calibrate", ["--config", str(self.config_path), "--manual", "--no-gui"])

    def bev_tune(self):
        if not self.calibration_ready:
            self.messagebox.showerror(
                "보정 필요", "현재 카메라 목록과 출력 크기로 '2. 자동 보정'을 먼저 완료하세요."
            )
            return
        self.run_task("BEV 카메라 정렬", "surround-bev-tune", ["--config", str(self.config_path)])

    def offline(self):
        self.run_task("Offline 합성", "surround-offline", ["--config", str(self.config_path)])

    def doctor(self):
        self.run_task("전체 진단", "surround-doctor", ["--config", str(self.config_path), "--ros"])

    def refine(self):
        source, reference = self.source_name.get(), self.reference_name.get()
        if not source or not reference or source == reference:
            self.messagebox.showwarning("카메라 선택", "수정할 카메라와 다른 기준 카메라를 선택하세요.")
            return
        self.run_task("부분 미세 보정", "surround-refine", ["--config", str(self.config_path), "--pair", f"{source},{reference}"])

    def start_realtime(self):
        if self.realtime and self.realtime.poll() is None:
            self.messagebox.showinfo("실행 중", "이미 실시간 합성이 실행 중입니다.")
            return
        if not self.calibration_ready:
            self.messagebox.showerror(
                "보정 필요",
                "calibration이 없거나 현재 카메라 목록/출력 크기와 다릅니다. 먼저 '2. 자동 보정'을 완료하세요.",
            )
            return
        try:
            command = executable_command(
                "surround-ros", "--ros-args", "-p", f"config:={self.config_path}"
            )
            self.realtime = subprocess.Popen(
                command, stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True, bufsize=1
            )
            self.state_text.set(f"실시간 실행 중 · {self.config.output.topic}")
            self.append_log(f"▶ 실시간 시작 → {self.config.output.topic}")
            self.start_live_preview()

            def reader():
                assert self.realtime is not None and self.realtime.stdout is not None
                for line in self.realtime.stdout:
                    self.events.put(("log", line))
                self.events.put(("realtime_done", self.realtime.wait()))

            threading.Thread(target=reader, daemon=True).start()
        except Exception as error:
            self.messagebox.showerror("실시간 시작 실패", str(error))

    def stop_realtime(self):
        if self.realtime and self.realtime.poll() is None:
            self.realtime.terminate()
            self.append_log("실시간 정지 요청")
        self.stop_live_preview()

    def start_live_preview(self):
        if self.preview_context is not None:
            return
        self.preview_stop.clear()

        def subscriber():
            try:
                import rclpy
                from cv_bridge import CvBridge
                from rclpy.context import Context
                from rclpy.executors import SingleThreadedExecutor
                from rclpy.qos import qos_profile_sensor_data
                from sensor_msgs.msg import Image

                context = Context()
                rclpy.init(context=context)
                node = rclpy.create_node("surround_view_ui_preview", context=context)
                self.preview_context = context
                self.preview_node = node
                bridge = CvBridge()
                last_frame = 0.0

                def callback(message):
                    nonlocal last_frame
                    now = time.monotonic()
                    if now - last_frame < 0.33 or self.events.qsize() > 3:
                        return
                    last_frame = now
                    try:
                        self.events.put(("live_preview", bridge.imgmsg_to_cv2(message, "bgr8")))
                    except Exception as error:
                        self.events.put(("log", f"[WARN] 실시간 preview 변환 실패: {error}"))

                node.create_subscription(
                    Image, self.config.output.topic, callback, qos_profile_sensor_data
                )
                executor = SingleThreadedExecutor(context=context)
                executor.add_node(node)
                while context.ok() and not self.preview_stop.is_set():
                    executor.spin_once(timeout_sec=0.1)
                executor.remove_node(node)
                executor.shutdown()
            except Exception as error:
                self.events.put(("log", f"[WARN] UI 실시간 preview 비활성: {error}"))
            finally:
                if self.preview_node is not None:
                    try:
                        self.preview_node.destroy_node()
                    except Exception:
                        pass
                self.preview_node = None
                self.preview_context = None

        threading.Thread(target=subscriber, daemon=True).start()

    def stop_live_preview(self):
        self.preview_stop.set()
        if self.preview_context is not None:
            try:
                self.preview_context.try_shutdown()
            except Exception:
                pass

    def load_preview(self):
        if not hasattr(self, "config") or not self.config.output.preview_path.is_file():
            return
        image = cv2.imread(str(self.config.output.preview_path), cv2.IMREAD_COLOR)
        if image is None:
            return
        self.display_image(image)

    def display_image(self, image):
        max_width, max_height = 700, 650
        scale = min(max_width / image.shape[1], max_height / image.shape[0], 1.0)
        if scale < 1.0:
            image = cv2.resize(image, None, fx=scale, fy=scale, interpolation=cv2.INTER_AREA)
        ok, encoded = cv2.imencode(".png", image)
        if ok:
            data = base64.b64encode(encoded.tobytes()).decode("ascii")
            self.preview_photo = self.tk.PhotoImage(data=data)
            self.preview.configure(image=self.preview_photo, text="")

    def close(self):
        if getattr(self, "poll_after", None):
            try:
                self.root.after_cancel(self.poll_after)
            except Exception:
                pass
            self.poll_after = None
        if self.task and self.task.poll() is None:
            self.task.terminate()
        if self.realtime and self.realtime.poll() is None:
            self.realtime.terminate()
        self.stop_live_preview()
        self.root.destroy()


def ui_main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description="Turnkey surround-view vehicle UI")
    parser.add_argument("--config", help="vehicle YAML config")
    args = parser.parse_args(argv)
    config_path = Path(args.config).expanduser().resolve() if args.config else default_config_path()
    if not config_path.is_file():
        print(f"ERROR: config 없음: {config_path}\n먼저 scripts/install_vehicle.sh를 실행하세요.", file=sys.stderr)
        return 2
    try:
        import tkinter as tk
    except ImportError as error:
        print("ERROR: python3-tk가 없습니다. scripts/install_vehicle.sh를 다시 실행하세요.", file=sys.stderr)
        print(str(error), file=sys.stderr)
        return 2
    root = tk.Tk()
    SurroundUI(root, config_path)
    root.mainloop()
    return 0


if __name__ == "__main__":
    raise SystemExit(ui_main())
