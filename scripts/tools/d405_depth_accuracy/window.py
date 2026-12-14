"""Live view of the exact RGB frame used for each estimate."""
import sys
import time
import tkinter as tk

import cv2
import numpy as np

from .geometry import CORNERS
from .observer import image_array


class LiveWindow:
    @classmethod
    def open(cls, marker_id):
        try:
            return cls(tk.Tk(), marker_id)
        except tk.TclError as error:
            print(f'无法打开预览窗口，使用终端显示：{error}', file=sys.stderr)
            return None

    def __init__(self, root, marker_id):
        self.root = root
        self.marker_id = marker_id
        root.title(f'D405 角点验证 · ArUco {marker_id}')
        view = tk.Frame(root, background='black')
        self.view = view
        self.image = None
        self.picture = tk.Label(view, text='等待相机画面', bg='black', fg='white')
        self.picture.place(relx=.5, rely=.5, anchor='center')
        footer = tk.Frame(root)
        footer.pack(side='bottom', fill='x')
        view.pack(fill='both', expand=True)
        self.caption = tk.Text(footer, width=1, height=8, wrap='char', state='disabled',
                               font='TkDefaultFont', relief='flat', background=footer.cget('background'),
                               padx=8, pady=4, highlightthickness=0, takefocus=False)
        self.caption.pack(fill='x')
        self.last_caption = None
        footer_height = self.caption.winfo_reqheight()
        root.geometry(f'800x{480 + footer_height}')
        root.minsize(640, 200 + footer_height)
        self.keys = ''
        self.redraw_at = 0
        self.shown_frame = None
        root.bind('<KeyPress>', lambda event: self.key(event.char.lower()))
        root.protocol('WM_DELETE_WINDOW', lambda: self.key('q'))

    def key(self, key):
        if key in ('s', 'q'):
            self.keys += key

    def poll(self):
        try:
            self.root.update()
            if not self.root.winfo_exists():
                return 'q'
        except tk.TclError:
            return 'q'
        keys, self.keys = self.keys, ''
        return keys

    def draw(self, msg, frame, report):
        if time.monotonic() < self.redraw_at:
            return
        self.redraw_at = time.monotonic() + 1 / 15
        self.display_error = True
        if msg.encoding not in ('mono8', 'rgb8', 'bgr8'):
            return
        channels = 1 if msg.encoding == 'mono8' else 3
        try:
            raw = image_array(msg, 'u1', channels)
        except ValueError:
            return
        if channels == 1:
            rgb = cv2.cvtColor(raw, cv2.COLOR_GRAY2RGB)
        elif msg.encoding == 'bgr8':
            rgb = cv2.cvtColor(raw, cv2.COLOR_BGR2RGB)
        else:
            rgb = raw.copy()
        if frame.pixels is not None:
            corners = frame.pixels.round().astype('int32')
            cv2.polylines(rgb, [corners], True, (255, 230, 0), 1)
            for name, pixel in zip(CORNERS, corners):
                cv2.putText(rgb, name, tuple(pixel), cv2.FONT_HERSHEY_SIMPLEX, .5, (255, 220, 0), 1)
            cells = frame.estimates['depth'].cells
            if cells:
                model = report.metadata['camera_streams']['color']
                points = [[*xy, 1.] for xy, _ in cells]
                uv = cv2.projectPoints(np.array(points), np.zeros(3), np.zeros(3),
                                       np.array(model['k']), np.array(model['d']))[0]
                colors = {'inlier': (0, 240, 80), 'missing': (160, 160, 160), 'rejected': (255, 70, 30)}
                for pixel, (_, state) in zip(uv[:, 0].round().astype(int), cells):
                    cv2.circle(rgb, tuple(pixel), 2, colors[state], -1)
        view_width, view_height = self.view.winfo_width(), self.view.winfo_height()
        scale = 1.0
        if view_width > 1 and view_height > 1:
            scale = min(scale, view_width / msg.width, view_height / msg.height)
        width, height = max(1, round(msg.width * scale)), max(1, round(msg.height * scale))
        if (width, height) != (msg.width, msg.height):
            rgb = cv2.resize(rgb, (width, height), interpolation=cv2.INTER_AREA)
        data = f'P6\n{width} {height}\n255\n'.encode() + rgb.tobytes()
        if self.image is None:
            self.image = tk.PhotoImage(data=data, format='PPM')
            self.picture.configure(image=self.image, text='')
        else:
            self.image.configure(data=data, format='PPM')
        previous = getattr(self, 'shown_frame', None)
        if previous is None or getattr(frame, 'rgb_stamp_ns', None) != getattr(previous, 'rgb_stamp_ns', None):
            self.shown_at = time.monotonic()
        self.shown_frame = frame
        self.display_error = False

    def status(self, report, frame, message, received_at=None):
        now = time.monotonic()
        age = now - getattr(self, 'shown_at', 0.)
        received_age = now - received_at if received_at is not None else None
        stale = (frame is None or age >= .5 or getattr(self, 'display_error', False)
                 or (received_age is not None and received_age >= .5))
        frame = self.shown_frame
        metrics = []
        if stale or frame is None:
            quality = '画面已暂停 · 显示上一帧' if frame is not None else '等待新的 RGB 帧'
        else:
            depth, pnp = (frame.estimates[k] for k in ('depth', 'pnp'))
            reasons = {'tag_missing': f'等待 ID {self.marker_id}', 'depth_coverage': '板面四周覆盖不足',
                       'local_partial': '部分角点有效', 'local_invalid': '邻域深度无效',
                       'depth_few_blocks': '有效区域不足', 'depth_few_inliers': '平面内点不足',
                       'depth_few_points': '有效深度点不足', 'depth_missing': '缺少同步深度帧'}
            quality = f"D405 {reasons.get(depth.status, depth.status)}   PnP {pnp.status}"
            m = depth.metrics
            if m.get('depth_source_frames', 1) > 1:
                metrics.append(f"融合 {m['depth_source_frames']} 帧")
            if 'depth_valid_corners' in m:
                method = report.metadata['config']['depth']['method']
                label = {'local_plane': '局部平面外推', 'disparity_spatial': '视差空间滤波', 'sdk_spatial_input': 'SDK 已滤波输入'}.get(method, '邻域中值')
                metrics.append(f"{label}  有效角点 {m['depth_valid_corners']}/4")
            if 'depth_blocks' in m:
                metrics.append(f"可用块 {m['depth_blocks']}/25   内点块 {m.get('depth_inlier_blocks', 0)}")
            if 'depth_center_z_mm' in m:
                metrics.append(f"中心 Z {m['depth_center_z_mm']:.1f} mm")
        if frame is not None:
            metrics.append(f'画面帧龄 {age:.2f} s')
        if received_age is not None:
            metrics.append(f'接收帧龄 {received_age:.2f} s')
        progress = message
        if report.started_at is not None:
            valid = [sum(all(f.estimates[k].valid(i) for i in range(4)) for f in report.frames) for k in ('depth', 'pnp')]
            progress = (f'已采 {len(report.frames)}/{report.capture_frames}   D405 四角有效 {valid[0]}   PnP 有效 {valid[1]}'
                        + '\n' + report.storage_status())
        legend = ('绿：邻域有效   灰：邻域无效' if report.metadata['config']['depth']['method'] in ('local', 'local_plane', 'disparity_spatial', 'sdk_spatial_input')
                  else '绿：平面内点   红：剔除   灰：缺失')
        value = '\n'.join((quality, '   '.join(metrics), progress,
                           legend + '     S 采集   Q 退出'))
        if self.last_caption != value:
            self.caption.configure(state='normal')
            self.caption.delete('1.0', 'end')
            self.caption.insert('1.0', value)
            self.caption.configure(state='disabled')
            self.last_caption = value

    def close(self):
        try:
            self.root.destroy()
        except tk.TclError:
            pass
