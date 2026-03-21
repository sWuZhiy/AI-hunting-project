import os
from ctypes import cdll

# 强制指定DLL路径（替换为您的实际路径）
dll_path = r"D:\Dr.Li\miicansdk\win\x64\miicam.dll"
os.environ['PATH'] = os.path.dirname(dll_path) + os.pathsep + os.environ['PATH']

try:
    camera_lib = cdll.LoadLibrary(dll_path)  # 显式加载
    print("DLL加载成功！")
except Exception as e:
    print(f"DLL加载失败: {str(e)}")

import time
import threading
import tkinter as tk
from tkinter import ttk, messagebox
from PIL import Image, ImageTk
import python.miicam as miicam


class MiicamCamera:
    def __init__(self):
        self.hcam = None
        self.is_connected = False  # 添加 is_connected 属性
        self.lock = threading.Lock()
        self.current_image = None
        self.preview_window = None
        self.preview_label = None
        self.save_dir = "captured_images"
        os.makedirs(self.save_dir, exist_ok=True)
        self.is_capturing = False  # 用于控制预览和捕获的标志

    def open(self):
        """打开相机"""
        devices = miicam.Miicam.EnumV2()
        if not devices:
            raise RuntimeError("No camera found")
        
        self.hcam = miicam.Miicam.Open(devices[0].id)
        if not self.hcam:
            raise RuntimeError("Failed to open camera")
        
        self.hcam.put_Option(miicam.MIICAM_OPTION_BYTEORDER, 0)
        self.hcam.put_AutoExpoEnable(1)
        self.is_connected = True  # 更新连接状态

    def close(self):
        """关闭相机"""
        if self.hcam:
            self.hcam.Close()
            self.hcam = None
        self.is_connected = False  # 更新连接状态

    def connect_camera(self, cam_index: int) -> bool:
        """连接指定索引的相机"""
        if self.is_connected:
            self.close()
        
        try:
            devices = miicam.Miicam.EnumV2()
            if not devices:
                raise RuntimeError("No camera found")
            
            if cam_index < 0 or cam_index >= len(devices):
                raise IndexError("Invalid camera index")
            
            self.hcam = miicam.Miicam.Open(devices[cam_index].id)
            if not self.hcam:
                raise RuntimeError("Failed to open camera")
            
            self.hcam.put_Option(miicam.MIICAM_OPTION_BYTEORDER, 0)
            self.hcam.put_AutoExpoEnable(1)
            self.is_connected = True
            return True
        except Exception as e:
            print(f"Camera connection failed: {str(e)}")
            self.is_connected = False
            return False

    def start_capture(self):
        """开始连续捕获"""
        if not self.hcam:
            self.open()
            
        self.is_capturing = True
        self.hcam.StartPullModeWithCallback(self._capture_callback, None)

    def stop_capture(self):
        """停止捕获"""
        self.is_capturing = False
        if self.hcam:
            self.hcam.Stop()

    def _capture_callback(self, nEvent, ctx):
        """相机回调函数"""
        if nEvent == miicam.MIICAM_EVENT_IMAGE:
            with self.lock:
                width, height = self.hcam.get_Size()
                buf = bytes(miicam.TDIBWIDTHBYTES(width * 24) * height)
                try:
                    self.hcam.PullImageV3(buf, 0, 24, 0, None)
                    self.current_image = (width, height, buf)
                except miicam.HRESULTException as e:
                    print(f"Capture failed: {e}")

    def capture(self, timeout=5.0):
        """
        捕获单张图像
        :param timeout: 超时时间(秒)
        :return: (width, height, image_data) 或 None
        """
        if not self.is_capturing:
            self.start_capture()
            
        start_time = time.time()
        while time.time() - start_time < timeout:
            if self.current_image:
                return self.current_image
            time.sleep(0.1)
        return None

    def snap(self, save_path: str) -> bool:
        """拍摄照片并保存到指定路径"""
        try:
            width, height = self.hcam.get_Size()
            buf = bytes(miicam.TDIBWIDTHBYTES(width * 24) * height)
            self.hcam.PullImageV3(buf, 0, 24, 0, None)
            img = Image.frombytes("RGB", (width, height), buf, "raw", "BGR", 0, 1)
            img.save(save_path)
            return True
        except Exception as e:
            print(f"拍照失败: {str(e)}")
            return False

    def auto_focus(self):
        """执行自动对焦"""
        if self.hcam:
            try:
                self.hcam.AwbOnce()
                self.hcam.put_AFMode(miicam.MIICAM_AFMODE_ONCE)
                time.sleep(1)
            except Exception as e:
                print(f"Auto focus failed: {e}")

    def show_preview(self, parent_window=None):
        """显示实时预览窗口"""
        if not self.hcam:
            messagebox.showerror("错误", "请先打开相机")
            return
        
        try:
            if self.preview_window and self.preview_window.winfo_exists():
                self.preview_window.lift()
                return
            
            self.preview_window = tk.Toplevel(parent_window)
            self.preview_window.title("相机实时预览")
            self.preview_window.geometry("800x600")
            
            control_frame = ttk.Frame(self.preview_window)
            control_frame.pack(fill=tk.X, padx=5, pady=5)
            
            ttk.Button(control_frame, text="自动对焦", command=self.auto_focus).pack(side=tk.LEFT, padx=5)
            ttk.Button(control_frame, text="拍照", command=self.capture_preview_image).pack(side=tk.LEFT, padx=5)
            
            self.preview_label = ttk.Label(self.preview_window)
            self.preview_label.pack(expand=True, fill=tk.BOTH)
            
            self.start_preview()
            self.preview_window.protocol("WM_DELETE_WINDOW", self.close_preview)

        except Exception as e:
            messagebox.showerror("预览错误", f"无法启动预览: {str(e)}")

    def start_preview(self):
        """开始实时预览"""
        if not self.hcam:
            return
        self.is_capturing = True
        self.hcam.StartPullModeWithCallback(self._capture_callback, None)
        threading.Thread(target=self._update_preview, daemon=True).start()

    def _update_preview(self):
        """更新预览图像"""
        while self.preview_window and self.preview_window.winfo_exists() and self.is_capturing:
            try:
                result = self.capture(timeout=0.1)
                if result:
                    width, height, img_data = result
                    image = Image.frombytes("RGB", (width, height), img_data)
                    
                    # 调整图像大小以适应窗口
                    window_width = self.preview_window.winfo_width()
                    window_height = self.preview_window.winfo_height() - 50
                    if window_width > 1 and window_height > 1:
                        ratio = min(window_width / width, window_height / height)
                        new_size = (int(width * ratio), int(height * ratio))
                        image = image.resize(new_size, Image.LANCZOS)
                    
                    photo = ImageTk.PhotoImage(image)
                    self.preview_label.configure(image=photo)
                    self.preview_label.image = photo
            except Exception as e:
                print(f"Preview update failed: {e}")
                break
            time.sleep(0.05)

    def capture_preview_image(self):
        """从预览中捕获图像并保存"""
        if self.current_image:
            timestamp = time.strftime("%Y%m%d_%H%M%S")
            save_path = os.path.join(self.save_dir, f"preview_{timestamp}.jpg")
            width, height, img_data = self.current_image
            image = Image.frombytes("RGB", (width, height), img_data)
            image.save(save_path)
            messagebox.showinfo("拍照成功", f"图像已保存到: {save_path}")

    def close_preview(self):
        """关闭预览窗口"""
        if self.preview_window:
            self.is_capturing = False
            if self.hcam:
                self.hcam.Stop()
            self.preview_window.destroy()
            self.preview_window = None
            self.preview_label = None

    def start_live_view(self, callback):
        """启动实时预览"""
        self.show_preview()  # 使用现有的 show_preview 方法启动预览

    def stop_live_view(self):
        """停止实时预览"""
        self.close_preview()
        