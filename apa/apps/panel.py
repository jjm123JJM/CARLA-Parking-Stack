"""本地驾驶员显示。仅呈现估计地图、车位候选及控制状态。"""
import tkinter as tk
from time import sleep
import cv2
import numpy as np
from apa.runtime.driver import Input, allowed

LABELS = dict(
    UNAVAILABLE="暂无可选车位",
    ALL_OCCUPIED="车位均已占用",
    INSUFFICIENT_EVIDENCE="观测信息不足",
    RISK_REJECTED="风险过高",
    INSUFFICIENT_MARGIN="安全余量不足",
    ARMING="请松开驾驶按键",
    SEARCH="采集环境",
    SELECT="请选择车位",
    CONFIRM="等待确认",
    PLANNING="规划中",
    SHIFT="换挡准备",
    FORWARD="前进调整",
    REVERSE="倒车入位",
    BRAKE="正在制动",
    HOLD="等待净空",
    PAUSED="已暂停",
    STOPPING="安全停车中",
    MANUAL="人工驾驶",
    PARKED="泊车完成",
    SAFE_STOP="安全停车",
    TAKEN_OVER="接管结束",
    CANCELLED="已取消",
    BLOCKED="持续受阻",
    NO_TARGET="无可用目标",
    NO_FEASIBLE_PATH="未找到可行轨迹",
    REPLAN_LIMIT="重规划次数已满",
    PAUSE_TIMEOUT="暂停超时",
    MANUAL_TIMEOUT="接管超时",
    SELECTION_TIMEOUT="选位超时",
    NEAR_OBSTACLE="超声近障",
    SENSOR_TIMEOUT="传感器超时",
    SENSOR_FAULT="传感器故障",
    LOCALIZATION_UNRELIABLE="定位不可靠",
)
DARK = "#0c1722"
MINT = "#61e3bf"
TEXT = "#f0f6fa"
DIM = "#a2b7c8"


class Panel:
    def __init__(self, *, hidden=False):
        self.root = tk.Tk()
        if hidden:
            self.root.withdraw()
        self.root.title("CARLA Parking Stack   /   驾驶员控制台")
        self.root.configure(bg=DARK)
        self.root.resizable(False, False)
        self.canvas = tk.Canvas(
            self.root, width=888, height=572, bg=DARK, highlightthickness=0
        )
        self.canvas.pack()
        self.closed = False
        self.keys = set()
        self.pending = Input()
        self.zones = []
        self.last = None
        self.root.protocol("WM_DELETE_WINDOW", self.close)
        self.root.bind("<KeyPress>", self.press)
        self.root.bind("<KeyRelease>", lambda e: self.keys.discard(e.keysym.lower()))
        self.root.bind("<FocusOut>", self.lost_focus)
        self.canvas.bind("<Button-1>", self.click)
        self.text(38, 40, "APA    /    正在连接仿真车辆", 22)
        self.root.update()

    def text(self, x, y, value, size=12, color=TEXT, bold=False, anchor="w"):
        self.canvas.create_text(
            x,
            y,
            text=value,
            anchor=anchor,
            fill=color,
            font=("Microsoft YaHei UI", -size, "bold" if bold else "normal"),
        )

    def lost_focus(self, e):
        self.keys.clear()
        if self.last and self.last.state in ("ARMING", "MANUAL"):
            self.send(Input("STOP"))

    def close(self):
        self.closed = True
        self.keys.clear()
        self.root.withdraw()

    def send(self, cmd):
        # 同一轮的停车请求优先，禁止双击穿透确认页。
        priorities = {"STOP": 4, "TAKEOVER": 3, "PAUSE": 2}
        if not self.pending.action or priorities.get(cmd.action, 1) > priorities.get(
            self.pending.action, 1
        ):
            self.pending = cmd

    def click(self, e):
        for poly, cmd in self.zones:
            if cv2.pointPolygonTest(poly, (e.x, e.y), False) >= 0:
                self.send(cmd)
                return

    def press(self, e):
        key = e.keysym.lower()
        if key in self.keys:
            return
        self.keys.add(key)
        if key == "escape":
            self.send(Input("STOP"))
        elif self.last:
            state = self.last.state
            cmd = {
                "space": "RESUME" if state == "PAUSED" else "PAUSE",
                "t": "TAKEOVER",
            }.get(key)
            if allowed(state, cmd):
                self.send(Input(cmd))

    def button(self, y, label, cmd, color=MINT):
        x = 572
        self.canvas.create_rectangle(x, y, 860, y + 49, fill=color, width=0)
        self.text(716, y + 24, label, 16, DARK, True, "center")
        self.zones.append(
            (np.array([[x, y], [860, y], [860, y + 49], [x, y + 49]], np.int32), cmd)
        )

    def draw(self, v):
        c = self.canvas
        c.delete("all")
        self.zones = []
        self.text(26, 28, "APA   /   局部泊车", 19, MINT, True)
        if v.cells is not None:
            grid = v.grid
            w, h = grid.width * grid.resolution_m, grid.height * grid.resolution_m
            scale = 500 / max(w, h)
            width, height = round(w * scale), round(h * scale)
            left, top = 280 - width // 2, 304 - height // 2
            self.text(
                534, 28, f"车头初始朝上  ·  估计地图   {w:g} × {h:g} m", 13, DIM, anchor="e"
            )

            def pixel(q):
                a = np.asarray(q)
                return np.rint(
                    np.stack(
                        (
                            280 + scale * (a[:, 1] - grid.center_y_m),
                            304 - scale * (a[:, 0] - grid.center_x_m),
                        ),
                        1,
                    )
                ).astype(np.int32)

            rgb = np.array([[19, 33, 46], [48, 70, 87], [201, 115, 92]], np.uint8)[
                v.cells
            ]
            rgb = cv2.resize(rgb, (width, height), interpolation=cv2.INTER_NEAREST)
            self.image = tk.PhotoImage(
                data=f"P6 {width} {height} 255 ".encode() + rgb.tobytes(), format="PPM"
            )
            c.create_image(left, top, image=self.image, anchor="nw")
            for k, q, status in v.slots:
                poly = pixel(q)
                active = k == v.selected
                color = "#ffd07b" if active else MINT if status == "ok" else "#a4b3bc"
                c.create_polygon(
                    *poly.flatten().tolist(),
                    outline=color,
                    fill="",
                    width=4 if active else 2,
                )
                label = {
                    "ok": "已选" if active else "可选",
                    "occupied": "占用",
                    "unknown": "观测不足",
                    "margin": "余量不足",
                    "risk": "风险过高",
                    "constrained": "路径受限",
                }.get(status, "不可达")
                self.text(*poly.mean(0), f"{k}  {label}", 13, color, True, "center")
                if status == "ok" and v.state in ("SELECT", "CONFIRM"):
                    self.zones.append((poly, Input("SELECT", k)))
            for path in v.path:
                c.create_line(*pixel(path).flatten().tolist(), fill="#ffce73", width=3)
            body = pixel(v.body)
            c.create_polygon(
                *body.flatten().tolist(), fill="#dae8ee", outline=TEXT, width=2
            )
            c.create_line(
                *body.mean(0), *body[:2].mean(0), arrow="last", width=5, fill="#167b77"
            )
        else:
            self.text(280, 286, "正在建立局部地图…", 18, DIM, anchor="center")
        self.text(572, 34, "CARLA    /    驾驶员控制", 14, DIM, True)
        self.text(572, 90, LABELS.get(v.state, v.state), 28, MINT, True)
        self.text(572, 144, f"{v.speed*3.6:.1f}  km/h", 24, TEXT, True)
        self.text(
            860,
            144,
            "目标   " + (str(v.selected) if v.selected is not None else "—"),
            16,
            TEXT,
            anchor="e",
        )
        state = v.state
        self.text(
            572,
            191,
            LABELS.get(v.reason, v.reason) if v.reason else f"仿真帧   {v.frame}",
            14,
            "#ffbd83" if v.reason else DIM,
        )
        if state in ("SELECT", "CONFIRM"):
            self.text(572, 238, "点击绿色车位，确认后车辆才会移动", 15)
            if v.selected is not None:
                self.button(
                    282, f"确认泊入   {v.selected}  号位", Input("CONFIRM", v.selected)
                )
            self.button(348, "取消泊车", Input("CANCEL"), DIM)
        elif state == "ARMING":
            self.text(572, 238, "松开 W / A / S / D 与空格后交接", 15)
            self.button(348, "取消接管并停车", Input("END"))
        elif state == "MANUAL":
            self.text(860, 191, "R" if v.reverse else "D", 16, MINT, True, "e")
            self.text(572, 230, "S 倒车    W 前进    A / D 转向", 15)
            self.text(572, 257, "松键停车  ·  空格刹车  ·  不再自动泊车", 14, DIM)
            self.button(348, "停车并结束接管", Input("END"))
        elif allowed(state, "TAKEOVER"):
            paused = state == "PAUSED"
            info = (
                f"连续净空   {min(v.clear,v.required)} / {v.required} 帧"
                if state in ("HOLD", "PAUSED", "BRAKE")
                else "暂停后停稳，恢复时重新规划"
            )
            self.text(572, 238, info, 15)
            self.button(
                282,
                "请求恢复    Space" if paused else "暂停泊车    Space",
                Input("RESUME" if paused else "PAUSE"),
            )
            self.button(348, "停稳后人工接管    T", Input("TAKEOVER"), "#ffc477")
        self.button(434, "安全停车    Esc", Input("STOP"), "#ff928b")
        self.text(572, 524, "同步仿真   ·   仅供研究", 13, DIM)
        self.last = v

    def poll(self, v):
        entering = v.state == "MANUAL" and (
            self.last is None or self.last.state != "MANUAL"
        )
        if self.closed:
            return Input("CLOSE")

        # 先处理旧画面的事件，避免状态转换时把同一位置的点击解释为另一操作。
        self.root.update()
        if self.closed:
            return Input("CLOSE")
        if entering:
            # 交接间隙排队的按键仍属旧画面，必须先释放再接受人工指令。
            self.await_release = bool(
                self.keys.intersection({"w", "a", "s", "d", "space"})
            )
        self.draw(v)
        self.root.update()
        if self.closed:
            return Input("CLOSE")
        if v.state in ("SELECT", "CONFIRM"):
            sleep(0.025)
        cmd, self.pending = self.pending, Input()
        if v.state == "ARMING" and not cmd.action:
            return Input(
                held=bool(self.keys.intersection({"w", "a", "s", "d", "space"}))
            )
        if cmd.action or v.state != "MANUAL":
            return cmd
        if getattr(self, "await_release", False):
            self.await_release = bool(
                self.keys.intersection({"w", "a", "s", "d", "space"})
            )
            return Input()
        if "space" in self.keys:
            return Input()
        return Input(
            drive=int("w" in self.keys) - int("s" in self.keys),
            steer=int("d" in self.keys) - int("a" in self.keys),
        )

    def finish(self, row):
        if not self.closed:
            self.zones = []
            name = row.get("outcome", row["status"])
            self.canvas.create_rectangle(554, 0, 888, 572, fill=DARK, width=0)
            self.text(572, 60, "本次任务结束", 16, DIM)
            self.text(572, 127, LABELS.get(name, name), 24, MINT, True)
            self.text(572, 185, "独立评价    " + row["status"], 17)
            self.text(572, 220, "停车核验    " + row.get("safety", "未确认"), 15, DIM)
            self.text(572, 265, "关闭窗口退出", 15, DIM)
            self.root.protocol("WM_DELETE_WINDOW", self.root.quit)
            self.root.bind("<Escape>", lambda e: self.root.quit())
            self.root.mainloop()
        self.root.destroy()
