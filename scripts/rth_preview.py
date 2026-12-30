#!/usr/bin/env python3
"""地面演示。只发送独立的返航预览数据，不调用飞行服务。"""
from pathlib import Path
import subprocess
import tkinter as tk
from tkinter import filedialog, ttk

import rosgraph
import roslib.packages
import rospkg
import rospy
from std_msgs.msg import UInt32MultiArray

TOPIC = "/indooruav/debug/rth_preview_data"


def distances(path, number):
    if not path or not Path(path).is_file():
        raise ValueError("请选择航线 YAML 文件")
    if not 1 <= number <= 4096:
        raise ValueError("停留点编号从 1 开始，最大为 4096")
    programs = roslib.packages.find_node("indooruav_waypoint", "rth_preview_distance")
    if not programs:
        raise ValueError("未找到距离计算程序，请先编译 indooruav_waypoint 并加载环境")
    result = subprocess.run([programs[0], str(path), str(number)], capture_output=True,
                            text=True, timeout=5)
    if result.returncode:
        raise ValueError(result.stderr.strip() or "航线读取失败")
    count, total, distance = map(int, result.stdout.split())
    return count, total, distance


def sample(path, number, start, current):
    try:
        number, start, current = map(int, (number, start, current))
    except ValueError:
        raise ValueError("停留点编号和两项电量都需要填写整数") from None
    if not (1 <= start <= 100 and 0 <= current <= start):
        raise ValueError("起飞电量为 1–100%，当前电量为 0% 至起飞电量")
    _, total, distance = distances(path, number)
    return [start, current, total, distance]


class PreviewWindow:
    def __init__(self, root):
        self.root = root
        self.publisher = None
        root.title("返航弹窗测试")
        root.configure(bg="#eef2f6")
        root.resizable(False, False)
        root.option_add("*Font", "TkDefaultFont")
        header = tk.Frame(root, bg="#142c42", padx=24, pady=18)
        header.pack(fill="x")
        tk.Label(header, text="返航弹窗测试", font=("sans", 17, "bold"),
                 bg="#142c42", fg="white").pack(anchor="w")
        tk.Label(header, text="地面模拟  ·  请保持电机停转，遥控器 APP 在前台",
                 bg="#142c42", fg="#bbd8ee").pack(anchor="w", pady=(6, 0))
        body = tk.Frame(root, bg="white", padx=22, pady=18)
        body.pack(fill="both", padx=14, pady=14)
        body.columnconfigure(1, weight=1)
        self.path = tk.StringVar()
        self.number = tk.StringVar(value="1")
        self.start = tk.StringVar(value="80")
        self.current = tk.StringVar(value="40")
        self.summary = tk.StringVar(value="从第 1 个停留点开始编号，忽略穿越点")
        self.status = tk.StringVar(value="仅发送模拟数据，点击弹窗按钮不会发出飞行指令。")
        for row, title in [(0, "航线文件"), (2, "目标停留点"), (3, "起飞电量"), (4, "当前电量")]:
            tk.Label(body, text=title, bg="white", fg="#263c50").grid(
                row=row, column=0, sticky="w", padx=(0, 18), pady=8)
        self.file_entry = ttk.Entry(body, textvariable=self.path, width=36, state="readonly")
        self.file_entry.grid(row=0, column=1, sticky="ew")
        ttk.Button(body, text="选择文件", command=self.choose).grid(row=0, column=2, padx=(10, 0))
        tk.Label(body, textvariable=self.summary, fg="#436789", bg="white").grid(
            row=1, column=1, columnspan=2, sticky="w", pady=(0, 10))
        self.stop = ttk.Spinbox(body, from_=1, to=4096, textvariable=self.number)
        self.stop.grid(row=2, column=1, sticky="ew")
        for row, field, low in [(3, self.start, 1), (4, self.current, 0)]:
            ttk.Spinbox(body, from_=low, to=100, textvariable=field).grid(row=row, column=1, sticky="ew")
            tk.Label(body, text="%", bg="white").grid(row=row, column=2, sticky="w", padx=10)
        self.send = tk.Button(body, text="模拟返航", command=self.preview, relief="flat",
                              bg="#1264a3", activebackground="#0d4d80", fg="white",
                              activeforeground="white", font=("sans", 12, "bold"), pady=9)
        self.send.grid(row=5, column=0, columnspan=3, sticky="ew", pady=(15, 12))
        self.note = tk.Label(body, textvariable=self.status, bg="white", fg="#486377",
                             wraplength=435, justify="left", anchor="w")
        self.note.grid(row=6, column=0, columnspan=3, sticky="ew")

    def choose(self):
        directory = Path(rospkg.RosPack().get_path("indooruav_waypoint")) / "waypoints"
        path = filedialog.askopenfilename(parent=self.root, initialdir=str(directory),
                                          filetypes=[("航线文件", "*.yaml *.yml")])
        if not path:
            return
        self.path.set(path)
        self.file_entry.xview_moveto(1)
        self.summary.set("")
        try:
            count, total, _ = distances(path, 1)
        except (ValueError, OSError, subprocess.TimeoutExpired) as exc:
            self.message(str(exc), True)
            return
        self.number.set("1")
        self.stop.configure(to=count)
        self.summary.set(f"共 {count} 个停留点  ·  总长 {total / 1000:.1f} m")
        self.message("编号从 1 开始，路程累计至选中的停留点。")

    def message(self, text, error=False):
        self.status.set(text)
        self.note.configure(fg="#aa3328" if error else "#20664e")

    def preview(self):
        try:
            data = sample(self.path.get(), self.number.get(), self.start.get(), self.current.get())
            if self.publisher is None or not self.publisher.get_num_connections():
                raise ValueError("未连接预览接收端，请确认已更新并启动实物控制节点。")
            self.publisher.publish(UInt32MultiArray(data=data))
        except (ValueError, OSError, subprocess.TimeoutExpired, rospy.ROSException) as exc:
            self.message(str(exc), True)
            return
        self.message(f"已发布模拟数据  ·  第 {self.number.get()} 个停留点  ·  "
                     f"已飞和返航各 {data[3] / 1000:.1f} m。请查看遥控器。")


def main():
    root = tk.Tk()
    window = PreviewWindow(root)
    if rosgraph.is_master_online():
        rospy.init_node("rth_preview", anonymous=True, disable_signals=True)
        window.publisher = rospy.Publisher(TOPIC, UInt32MultiArray, queue_size=1, latch=False)
    else:
        window.send.configure(state="disabled")
        window.message("尚未连接 ROS Master，请启动 ROS 后重新打开测试窗口。", True)
    root.mainloop()


if __name__ == "__main__":
    main()
