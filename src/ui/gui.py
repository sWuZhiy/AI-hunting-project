# -*- coding: utf-8 -*-
"""
原 IntegratedApp 类及其所有界面方法
"""
import os
import time
import csv
import glob
import shutil
import cv2  # 添加OpenCV导入
import threading
from tkinter import *
from tkinter import ttk, messagebox, filedialog
from PIL import Image, ImageTk
import numpy as np
from PIL import Image as PILImage
from config import DEFAULT_SAVE_DIR, DEFAULT_RESULTS_DIR, class_names,Z_AXIS_SINGLE_STEP
from hardware.z_axis import ZAxisController
from hardware.motor_card import mccard
import python.miicam as miicam
from analysis.model import InferenceConfig, modellib, BEP_MODEL_PATH
from analysis.postprocess import nms
from analysis.logic import run_analysis
from hardware.camera import MiicamCamera  # 导入新的相机类
import logging
import math

# 配置日志
logging.basicConfig(
    level=logging.INFO,
    format='%(asctime)s - %(name)s - %(levelname)s - %(message)s'
)
logger = logging.getLogger("ZAxisController")


class IntegratedApp:
    def __init__(self, root: Tk):
        self.root = root
        self.root.title("石墨烯扫描与分析系统 · 集成版")
        self.root.geometry("900x1000")

        self.tab = ttk.Notebook(root)
        self.tab.pack(fill="both", expand=True)
        self.scan_tab = ttk.Frame(self.tab)
        self.analysis_tab = ttk.Frame(self.tab)
        self.results_tab = ttk.Frame(self.tab)
        self.tab.add(self.scan_tab, text="扫描控制")
        self.tab.add(self.analysis_tab, text="分析设置")
        self.tab.add(self.results_tab, text="结果查看")
        self.camera_tab = ttk.Frame(self.tab)
        self.tab.add(self.camera_tab, text="相机设置")

        self.save_dir = DEFAULT_SAVE_DIR
        self.results_dir = DEFAULT_RESULTS_DIR
        os.makedirs(self.save_dir, exist_ok=True)
        os.makedirs(self.results_dir, exist_ok=True)

        self.cam = MiicamCamera()  # 使用新的相机类
        self.z_axis = ZAxisController()
        self.x_pos = self.y_pos = self.z_pos = 0.0
        self.scan_in_progress = False
        self.analysis_in_progress = False

        #z轴模式变量
        self.z_axis_mode = Z_AXIS_SINGLE_STEP  # 从config导入
        self.auto_focus_running = False  # 添加自动调焦运行状态标志

        self._build_scan_tab()
        self._build_analysis_tab()
        self._build_results_tab()
        self._build_camera_tab()

        threading.Thread(target=self._update_coord_loop, daemon=True).start()

    #-------------------GUI界面选项设置------------------

    #-------------------扫描控制界面----------------------
    def _build_scan_tab(self):
        tab = self.scan_tab
        
        # 添加滚动区域
        canvas = Canvas(tab)
        scrollbar = ttk.Scrollbar(tab, orient="vertical", command=canvas.yview)
        scrollable_frame = ttk.Frame(canvas)

        scrollable_frame.bind(
            "<Configure>",
            lambda e: canvas.configure(scrollregion=canvas.bbox("all"))
        )

        canvas.create_window((0, 0), window=scrollable_frame, anchor="nw")
        canvas.configure(yscrollcommand=scrollbar.set)

        canvas.pack(side="left", fill="both", expand=True)
        scrollbar.pack(side="right", fill="y")
        
        ctrl = ttk.LabelFrame(scrollable_frame, text="电机控制")
        ctrl.pack(fill="x", padx=10, pady=5)

        ttk.Label(ctrl, text="串口:").grid(row=0, column=0, padx=5, pady=5)
        self.port_var = StringVar(value="COM3")
        ttk.Combobox(ctrl, textvariable=self.port_var,
                    values=[f"COM{i}" for i in range(1, 21)],
                    width=8, state="readonly").grid(row=0, column=1, padx=5)

        ttk.Button(ctrl, text="连接", command=self._connect_motor).grid(row=0, column=2, padx=5)

        ttk.Label(ctrl, text="步长(mm):").grid(row=1, column=0, padx=5, pady=5)
        self.step_entry = ttk.Entry(ctrl, width=8)
        self.step_entry.insert(0, "0.1")
        self.step_entry.grid(row=1, column=1, padx=5)


        coord_lbl = ttk.Label(ctrl, text="当前坐标(mm):")
        coord_lbl.grid(row=0, column=3, rowspan=2, padx=10)
        self.coord_display = ttk.Label(ctrl, text="X: 0.00  Y: 0.00  Z: 0.00")
        self.coord_display.grid(row=0, column=4, rowspan=2, padx=5)

        move = ttk.LabelFrame(scrollable_frame, text="手动移动")
        move.pack(fill="x", padx=10, pady=5)

        for idx, (label, axis, dir_) in enumerate(
                [("X+", 0, 1), ("X-", 0, -1), ("Y+", 1, 1), ("Y-", 1, -1)]):
            ttk.Button(move, text=label, width=6,
                    command=lambda a=axis, d=dir_: self._move_axis(a, d)
                    ).grid(row=idx//2, column=idx % 2, padx=5, pady=3)

        home = ttk.Frame(move)
        home.grid(row=0, column=2, rowspan=2, padx=10)
        for idx, ax in enumerate(range(2)):
            ttk.Button(home, text=f"回零{'XY'[idx]}",
                    command=lambda a=ax: self._home_axis(a)).pack(fill="x", pady=2)
        ttk.Button(home, text="一键XY回零并清零",
                command=self._home_xyz_and_reset).pack(fill="x", pady=6)

        # Z轴控制部分 
        z_control = ttk.LabelFrame(scrollable_frame, text="Z轴控制 (新协议)")
        z_control.pack(fill="x", padx=10, pady=5)

        # 连接状态显示
        conn_frame = ttk.Frame(z_control)
        conn_frame.pack(fill="x", pady=5)
        ttk.Label(conn_frame, text="Z轴状态:").pack(side="left", padx=5)
        self.z_status_var = StringVar(value="未连接")
        ttk.Label(conn_frame, textvariable=self.z_status_var, foreground="red").pack(side="left", padx=5)
        ttk.Button(conn_frame, text="连接Z轴", command=self._connect_z_axis).pack(side="left", padx=5)

        # 速度设置
        speed_frame = ttk.Frame(z_control)
        speed_frame.pack(fill="x", pady=5)
        ttk.Label(speed_frame, text="Z轴速度 (0-64):").pack(side="left", padx=5)
        self.z_speed_var = IntVar(value=5)
        ttk.Entry(speed_frame, textvariable=self.z_speed_var, width=8).pack(side="left", padx=5)
        ttk.Button(speed_frame, text="设置速度", command=self._set_z_speed).pack(side="left", padx=5)
        
        # 在速度设置后添加微调速度控制
        fine_speed_frame = ttk.Frame(z_control)
        fine_speed_frame.pack(fill="x", pady=5)
        ttk.Label(fine_speed_frame, text="微调速度(um/s):").pack(side="left", padx=5)
        self.fine_speed_var = DoubleVar(value=40)  # 默认微调速度
        ttk.Entry(fine_speed_frame, textvariable=self.fine_speed_var, width=8).pack(side="left", padx=5)
        ttk.Button(fine_speed_frame, text="设置", command=self._set_fine_speed).pack(side="left", padx=5)        
        
        # 步长设置
        step_frame = ttk.Frame(z_control)
        step_frame.pack(fill="x", pady=5)
        ttk.Label(step_frame, text="单步步长(μm):").pack(side="left", padx=5)  # 改为μm单位
        self.z_step_var = DoubleVar(value=10.0)  # 默认值改为10μm (0.1mm)
        ttk.Entry(step_frame, textvariable=self.z_step_var, width=8).pack(side="left", padx=5)
        
        # 添加设置按钮
        ttk.Button(step_frame, text="设置", command=self._set_z_step_size).pack(side="left", padx=5)
        # 位置显示和设置
        pos_frame = ttk.Frame(z_control)
        pos_frame.pack(fill="x", pady=5)
        ttk.Label(pos_frame, text="当前位置(mm):").pack(side="left", padx=5)
        self.z_pos_var = StringVar(value="0.00")
        ttk.Label(pos_frame, textvariable=self.z_pos_var).pack(side="left", padx=5)
        ttk.Button(pos_frame, text="刷新位置", command=self._refresh_z_position).pack(side="left", padx=5)
        move_status_frame = ttk.Frame(z_control)
        move_status_frame.pack(fill="x", pady=5)
        ttk.Label(move_status_frame, text="移动状态:").pack(side="left", padx=5)
        self.z_move_status = ttk.Label(move_status_frame, text="未知", foreground="gray")
        self.z_move_status.pack(side="left", padx=5)    
        set_pos_frame = ttk.Frame(z_control)
        set_pos_frame.pack(fill="x", pady=5)
        ttk.Label(set_pos_frame, text="目标位置(mm):").pack(side="left", padx=5)
        self.z_target_var = DoubleVar(value=0.0)
        ttk.Entry(set_pos_frame, textvariable=self.z_target_var, width=8).pack(side="left", padx=5)
        ttk.Button(set_pos_frame, text="移动到", command=self._move_z_to_position).pack(side="left", padx=5)
        self._update_z_status()
        #切换按钮
        mode_frame = ttk.Frame(z_control)
        mode_frame.pack(fill="x", pady=5)
        ttk.Label(mode_frame, text="Z轴模式:").pack(side="left", padx=5)
        self.z_mode_var = StringVar()
        self.z_mode_var.set("单步模式" if self.z_axis_mode else "连续模式")
        ttk.Label(mode_frame, textvariable=self.z_mode_var).pack(side="left", padx=5)
        ttk.Button(mode_frame, text="切换模式", command=self._toggle_z_mode).pack(side="left", padx=5)


        # 控制按钮
        z_btn_frame = ttk.Frame(z_control)
        z_btn_frame.pack(fill="x", pady=5)
        ttk.Button(z_btn_frame, text="Z上升", command=self._z_move_up).pack(side="left", padx=5)
        ttk.Button(z_btn_frame, text="Z下降", command=self._z_move_down).pack(side="left", padx=5)
        ttk.Button(z_btn_frame, text="Z停止", command=self._z_stop).pack(side="left", padx=5)
        ttk.Button(z_btn_frame, text="Z标零", command=self._z_seek_zero).pack(side="left", padx=5)
        ttk.Button(z_btn_frame, text="Z回零", command=self._z_home).pack(side="left", padx=5)

        # 添加精细移动控制
        fine_move_frame = ttk.LabelFrame(scrollable_frame, text="精细移动控制")
        fine_move_frame.pack(fill="x", padx=10, pady=5)
    
        # 距离输入
        dist_frame = ttk.Frame(fine_move_frame)
        dist_frame.pack(fill="x", pady=5)
        ttk.Label(dist_frame, text="移动距离(um):").pack(side="left", padx=5)
        self.fine_dist_var = DoubleVar(value=1.0)
        ttk.Entry(dist_frame, textvariable=self.fine_dist_var, width=8).pack(side="left", padx=5)
    
        # 移动按钮
        btn_frame = ttk.Frame(fine_move_frame)
        btn_frame.pack(fill="x", pady=5)
        ttk.Button(btn_frame, text="微升", 
                command=lambda: self._fine_move('up')).pack(side="left", padx=5)
        ttk.Button(btn_frame, text="微降", 
                command=lambda: self._fine_move('down')).pack(side="left", padx=5)
        ttk.Button(btn_frame, text="停止", 
                command=self._stop_fine_move).pack(side="left", padx=5)


    #-------------------自动扫描菜单-------------------

        scan = ttk.LabelFrame(scrollable_frame, text="自动扫描")
        scan.pack(fill="x", padx=10, pady=5)

        # 添加X/Y轴独立步长设置
        step_frame = ttk.Frame(scan)
        step_frame.pack(fill="x", pady=5)
        ttk.Label(step_frame, text="X步长(mm):").pack(side="left", padx=5)
        self.x_step_var = DoubleVar(value=0.2)
        ttk.Entry(step_frame, textvariable=self.x_step_var, width=8).pack(side="left", padx=5)

        ttk.Label(step_frame, text="Y步长(mm):").pack(side="left", padx=5)
        self.y_step_var = DoubleVar(value=0.15)
        ttk.Entry(step_frame, textvariable=self.y_step_var, width=8).pack(side="left", padx=5)
    
        # 添加扫描范围设置
        range_frame = ttk.Frame(scan)
        range_frame.pack(fill="x", pady=5)
        ttk.Label(range_frame, text="扫描宽度(mm):").pack(side="left", padx=5)
        self.scan_width_var = DoubleVar(value=20.0)
        ttk.Entry(range_frame, textvariable=self.scan_width_var, width=8).pack(side="left", padx=5)
    
        ttk.Label(range_frame, text="扫描高度(mm):").pack(side="left", padx=5)
        self.scan_height_var = DoubleVar(value=10.0)
        ttk.Entry(range_frame, textvariable=self.scan_height_var, width=8).pack(side="left", padx=5)
    
        # 添加稳定时间设置
        stability_frame = ttk.Frame(scan)
        stability_frame.pack(fill="x", pady=5)
        ttk.Label(stability_frame, text="稳定时间(秒):").pack(side="left", padx=5)
        self.stability_time_var = DoubleVar(value=0.3)
        ttk.Entry(stability_frame, textvariable=self.stability_time_var, width=8).pack(side="left", padx=5)
    
        # 添加清晰度阈值设置
        sharpness_frame = ttk.Frame(scan)
        sharpness_frame.pack(fill="x", pady=5)
        ttk.Label(sharpness_frame, text="清晰度阈值:").pack(side="left", padx=5)
        self.sharpness_threshold_var = DoubleVar(value=24)
        ttk.Entry(sharpness_frame, textvariable=self.sharpness_threshold_var, width=8).pack(side="left", padx=5)
    
        # 保存目录设置 - 修改为使用 pack
        save_dir_frame = ttk.Frame(scan)
        save_dir_frame.pack(fill="x", padx=5, pady=5)
    
        ttk.Label(save_dir_frame, text="保存目录:").pack(side="left", padx=5)
        self.save_dir_var = StringVar(value=self.save_dir)
        save_dir_entry = ttk.Entry(save_dir_frame, textvariable=self.save_dir_var, width=40)
        save_dir_entry.pack(side="left", padx=5, fill="x", expand=True)
        ttk.Button(save_dir_frame, text="浏览", command=self._browse_save_dir).pack(side="left", padx=5)

        # 按钮栏 - 修改为使用 pack
        btn_bar = ttk.Frame(scan)
        btn_bar.pack(fill="x", pady=8)

        ttk.Button(btn_bar, text="开始扫描", command=self._start_scan_thread).pack(side="left", padx=5)
        ttk.Button(btn_bar, text="停止扫描", command=self._stop_scan).pack(side="left", padx=5)
    
        # 添加扫描预览选项
        preview_frame = ttk.Frame(scan)
        preview_frame.pack(fill="x", pady=5)
        self.preview_scan_var = BooleanVar(value=True)
        ttk.Checkbutton(preview_frame, text="实时预览扫描", variable=self.preview_scan_var).pack(side="left", padx=5)
    
        emergency_btn = Button(btn_bar, text="急停全部", fg="white", bg="red",
                            activebackground="darkred",
                            font=("Segoe UI", 10, "bold"),
                            command=self._emergency_stop)
        emergency_btn.pack(side="left", padx=5)

        self.scan_status = ttk.Label(scrollable_frame, text="就绪", relief="sunken", anchor="w")
        self.scan_status.pack(fill="x", padx=10, pady=5)
    
        # 添加扫描预览窗口
        self.scan_preview_label = ttk.Label(scrollable_frame)
        self.scan_preview_label.pack(pady=5)
    #------------------拍摄区-----------------
        # 在扫描控制标签页的适当位置添加手动拍摄区域（可以放在自动扫描区域之前）
        manual_capture = ttk.LabelFrame(scrollable_frame, text="手动拍摄")
        manual_capture.pack(fill="x", padx=10, pady=5)

        # 保存目录设置
        manual_save_frame = ttk.Frame(manual_capture)
        manual_save_frame.pack(fill="x", padx=5, pady=5)
        ttk.Label(manual_save_frame, text="保存目录:").pack(side="left", padx=5)
        self.manual_save_dir_var = StringVar(value=DEFAULT_SAVE_DIR)
        ttk.Entry(manual_save_frame, textvariable=self.manual_save_dir_var, width=30).pack(side="left", padx=5, fill="x", expand=True)
        ttk.Button(manual_save_frame, text="浏览", command=self._browse_manual_save_dir).pack(side="left", padx=5)

        # 创建手动拍摄控制按钮
        capture_btn_frame = ttk.Frame(manual_capture)
        capture_btn_frame.pack(pady=5)

        ttk.Button(capture_btn_frame, text="自动对焦", 
                command=self._auto_focus).pack(side="left", padx=5)
        ttk.Button(capture_btn_frame, text="拍摄照片", 
                command=self._capture_photo).pack(side="left", padx=5)
        ttk.Button(capture_btn_frame, text="打开预览", 
                command=self._show_preview).pack(side="left", padx=5)

        # 添加拍摄状态显示
        self.capture_status = ttk.Label(manual_capture, text="就绪", relief="sunken", anchor="w")
        self.capture_status.pack(fill="x", padx=5, pady=5)



    def _build_analysis_tab(self):
        tab = self.analysis_tab
        dir_frame = ttk.LabelFrame(tab, text="目录设置")
        dir_frame.pack(fill="x", padx=10, pady=5)

        ttk.Label(dir_frame, text="输入目录:").grid(row=0, column=0, padx=5, pady=5, sticky="w")
        self.input_dir_var = StringVar(value=self.save_dir)
        ttk.Entry(dir_frame, textvariable=self.input_dir_var, width=40).grid(row=0, column=1, padx=5)
        ttk.Button(dir_frame, text="浏览", command=self._browse_input_dir).grid(row=0, column=2, padx=5)

        ttk.Label(dir_frame, text="输出目录:").grid(row=1, column=0, padx=5, pady=5, sticky="w")
        self.output_dir_var = StringVar(value=self.results_dir)
        ttk.Entry(dir_frame, textvariable=self.output_dir_var, width=40).grid(row=1, column=1, padx=5)
        ttk.Button(dir_frame, text="浏览", command=self._browse_output_dir).grid(row=1, column=2, padx=5)

        param_frame = ttk.LabelFrame(tab, text="分析参数")
        param_frame.pack(fill="x", padx=10, pady=5)

        ttk.Label(param_frame, text="放大倍数:").grid(row=0, column=0, padx=5, pady=5, sticky="w")
        self.mag_var = IntVar(value=5)
        ttk.Combobox(param_frame, textvariable=self.mag_var,
                    values=[5, 10, 20, 50, 100], state="readonly").grid(row=0, column=1, padx=5, sticky="w")

        ttk.Label(param_frame, text="目标层数:").grid(row=1, column=0, padx=5, pady=5, sticky="w")
        self.layer_var = StringVar(value="monolayer")
        ttk.Combobox(param_frame, textvariable=self.layer_var,
                    values=["monolayer", "few-layer", "multilayer"], state="readonly").grid(row=1, column=1, padx=5, sticky="w")

        ttk.Label(param_frame, text="最小置信度:").grid(row=2, column=0, padx=5, pady=5, sticky="w")
        self.conf_var = DoubleVar(value=0.6)
        ttk.Entry(param_frame, textvariable=self.conf_var, width=8).grid(row=2, column=1, padx=5, sticky="w")

        ttk.Label(param_frame, text="最小尺寸(um):").grid(row=3, column=0, padx=5, pady=5, sticky="w")
        self.size_var = DoubleVar(value=5.0)
        ttk.Entry(param_frame, textvariable=self.size_var, width=8).grid(row=3, column=1, padx=5, sticky="w")

        btn_frame = ttk.Frame(tab)
        btn_frame.pack(fill="x", padx=10, pady=5)
        self.analyze_btn = ttk.Button(btn_frame, text="开始分析", command=self._start_analysis_thread)
        self.analyze_btn.pack(side="left", padx=5)
        ttk.Button(btn_frame, text="停止分析", command=self._stop_analysis).pack(side="left", padx=5)

        self.progress_var = DoubleVar(value=0.0)
        ttk.Progressbar(tab, variable=self.progress_var, maximum=100).pack(fill="x", padx=10, pady=5)
        self.analysis_status = ttk.Label(tab, text="就绪", relief="sunken", anchor="w")
        self.analysis_status.pack(fill="x", padx=10, pady=5)

    def _build_results_tab(self):
        tab = self.results_tab
        list_frame = ttk.LabelFrame(tab, text="分析结果")
        list_frame.pack(fill="both", expand=True, padx=10, pady=5)

        cols = ("filename", "machine_x", "machine_y", "class", "score", "size", "position", "orig_path", "result_path")
        self.results_tree = ttk.Treeview(list_frame, columns=cols, show="headings")
        col_names = ["文件名", "机器X坐标", "机器Y坐标", "类别", "置信度", "尺寸(um)", "位置", "原始路径", "结果路径"]
        col_widths = [150, 100, 100, 80, 80, 100, 150, 0, 0]
        for c, w, name in zip(cols, col_widths, col_names):
            self.results_tree.heading(c, text=name)
            self.results_tree.column(c, width=w, stretch=False)
        scroll = ttk.Scrollbar(list_frame, orient="vertical", command=self.results_tree.yview)
        self.results_tree.configure(yscrollcommand=scroll.set)
        self.results_tree.pack(side="left", fill="both", expand=True)
        scroll.pack(side="right", fill="y")

        action_frame = ttk.Frame(tab)
        action_frame.pack(fill="x", padx=10, pady=5)
        ttk.Button(action_frame, text="删除选中项", command=self._delete_selected_results).pack(side="left", padx=5)
        ttk.Button(action_frame, text="导出CSV和图片", command=self._export_results_to_csv_and_images).pack(side="left", padx=5)
        ttk.Button(action_frame, text="清空结果", command=self._clear_results).pack(side="left", padx=5)
        ttk.Button(action_frame, text="导入结果", command=self._import_results).pack(side="left", padx=5)

        prev = ttk.LabelFrame(tab, text="图像预览")
        prev.pack(fill="x", padx=10, pady=5)
        self.image_label = ttk.Label(prev)
        self.image_label.pack(pady=5)
        self.results_tree.bind("<<TreeviewSelect>>", self._show_selected_image)
        # 新增移动按钮
        ttk.Button(action_frame, text="移动到选定位置", 
                command=self._move_to_selected_position).pack(side="left", padx=5)
    #---------------相机界面设置---------------------
    def _build_camera_tab(self):
        tab = self.camera_tab

        # 相机连接
        conn_frame = ttk.LabelFrame(tab, text="相机连接")
        conn_frame.pack(fill="x", padx=10, pady=5)
        self.cam_status_var = StringVar(value="未连接")
        ttk.Label(conn_frame, text="状态:").grid(row=0, column=0, padx=5, pady=5)
        self.cam_status_label = ttk.Label(conn_frame, textvariable=self.cam_status_var, foreground="red")
        self.cam_status_label.grid(row=0, column=1, padx=5)
        ttk.Button(conn_frame, text="刷新相机", command=self._refresh_cameras).grid(row=0, column=2, padx=5)
        ttk.Button(conn_frame, text="连接相机", command=self._connect_camera).grid(row=0, column=3, padx=5)

        # 分辨率设置
        res_frame = ttk.LabelFrame(tab, text="图像分辨率")
        res_frame.pack(fill="x", padx=10, pady=5)
        ttk.Label(res_frame, text="分辨率:").grid(row=0, column=0, padx=5, pady=5)
        self.res_var = StringVar()
        self.res_combobox = ttk.Combobox(res_frame, textvariable=self.res_var, state="readonly")
        self.res_combobox.grid(row=0, column=1, padx=5)
        self.res_combobox.bind("<<ComboboxSelected>>", self._on_resolution_changed)

        # 曝光控制
        expo_frame = ttk.LabelFrame(tab, text="曝光控制")
        expo_frame.pack(fill="x", padx=10, pady=5)
        self.auto_expo_var = BooleanVar(value=True)
        ttk.Checkbutton(expo_frame, text="自动曝光", variable=self.auto_expo_var, command=self._toggle_auto_expo).grid(row=0, column=0, padx=5, pady=5, columnspan=2)

        ttk.Label(expo_frame, text="曝光时间(us):").grid(row=1, column=0, padx=5, pady=5)
        self.expo_time_var = IntVar(value=10000)
        self.expo_time_slider = ttk.Scale(expo_frame, from_=100, to=100000, variable=self.expo_time_var, command=self._on_expo_time_changed)
        self.expo_time_slider.grid(row=1, column=1, padx=5, sticky="ew")
        self.expo_time_label = ttk.Label(expo_frame, text="10000")
        self.expo_time_label.grid(row=1, column=2, padx=5)

        ttk.Label(expo_frame, text="增益(%):").grid(row=2, column=0, padx=5, pady=5)
        self.gain_var = IntVar(value=0)
        self.gain_slider = ttk.Scale(expo_frame, from_=0, to=100, variable=self.gain_var, command=self._on_gain_changed)
        self.gain_slider.grid(row=2, column=1, padx=5, sticky="ew")
        self.gain_label = ttk.Label(expo_frame, text="0")
        self.gain_label.grid(row=2, column=2, padx=5)
        expo_frame.columnconfigure(1, weight=1)

        # 白平衡设置
        wb_frame = ttk.LabelFrame(tab, text="白平衡")
        wb_frame.pack(fill="x", padx=10, pady=5)
        ttk.Button(wb_frame, text="自动白平衡", command=self._auto_white_balance).grid(row=0, column=0, padx=5, pady=5, columnspan=2)

        ttk.Label(wb_frame, text="色温:").grid(row=1, column=0, padx=5, pady=5)
        self.temp_var = IntVar(value=miicam.MIICAM_TEMP_DEF)
        self.temp_slider = ttk.Scale(wb_frame, from_=miicam.MIICAM_TEMP_MIN, to=miicam.MIICAM_TEMP_MAX, variable=self.temp_var, command=self._on_temp_changed)
        self.temp_slider.grid(row=1, column=1, padx=5, sticky="ew")
        self.temp_label = ttk.Label(wb_frame, text=str(miicam.MIICAM_TEMP_DEF))
        self.temp_label.grid(row=1, column=2, padx=5)

        ttk.Label(wb_frame, text="色调:").grid(row=2, column=0, padx=5, pady=5)
        self.tint_var = IntVar(value=miicam.MIICAM_TINT_DEF)
        self.tint_slider = ttk.Scale(wb_frame, from_=miicam.MIICAM_TINT_MIN, to=miicam.MIICAM_TINT_MAX, variable=self.tint_var, command=self._on_tint_changed)
        self.tint_slider.grid(row=2, column=1, padx=5, sticky="ew")
        self.tint_label = ttk.Label(wb_frame, text=str(miicam.MIICAM_TINT_DEF))
        self.tint_label.grid(row=2, column=2, padx=5)
        wb_frame.columnconfigure(1, weight=1)

        # 添加自动调焦参数设置
        af_frame = ttk.LabelFrame(tab, text="自动调焦参数")
        af_frame.pack(fill="x", padx=10, pady=5)
    
        # 步长设置
        step_frame = ttk.Frame(af_frame)
        step_frame.pack(fill="x", pady=5)
        ttk.Label(step_frame, text="步长(μm)(下限0.1):").pack(side="left", padx=5)
        self.af_step_var = DoubleVar(value=1.0)  # 默认步长5微米
        ttk.Entry(step_frame, textvariable=self.af_step_var, width=8).pack(side="left", padx=5)
    
        # 范围设置
        range_frame = ttk.Frame(af_frame)
        range_frame.pack(fill="x", pady=5)
        ttk.Label(range_frame, text="范围(μm)(上限3000):").pack(side="left", padx=5)
        self.af_range_var = DoubleVar(value=40.0)  # 默认范围200微米
        ttk.Entry(range_frame, textvariable=self.af_range_var, width=8).pack(side="left", padx=5)

        # 打开预览窗口按钮
        open_prev_btn = ttk.Button(tab, text="打开实时预览窗口", command=self._open_preview_window)
        open_prev_btn.pack(pady=10)

        # 初始化
        self._update_camera_status()

    def _refresh_cameras(self):
        try:
            cameras = miicam.Miicam.EnumV2()
            if not cameras:
                messagebox.showwarning("警告", "未发现相机设备")
                return
            resolutions = [f"{res.width}x{res.height}" for res in cameras[0].model.res]
            self.res_combobox["values"] = resolutions
            if resolutions:
                self.res_combobox.current(0)
        except Exception as e:
            messagebox.showerror("错误", f"刷新相机失败: {str(e)}")

    def _connect_camera(self):
        if self.cam.is_connected:
            self.cam.close()
            self._update_camera_status()
            return
        success = self.cam.connect_camera(0)  # 使用新增的 connect_camera 方法
        if success:
            self._update_camera_status()
            self._refresh_cameras()
        else:
            messagebox.showerror("错误", "相机连接失败")

    def _update_camera_status(self):
        if self.cam.is_connected:  # 使用新增的 is_connected 属性
            self.cam_status_var.set("已连接")
            self.cam_status_label.config(foreground="green")
        else:
            self.cam_status_var.set("未连接")
            self.cam_status_label.config(foreground="red")

    def _on_resolution_changed(self, event):
        if not self.cam.is_connected:
            return
        res_str = self.res_var.get()
        if res_str:
            width, height = map(int, res_str.split('x'))
            self.cam.cam_width = width
            self.cam.cam_height = height
            self.cam.hcam.SetSize(width, height)

    def _toggle_auto_expo(self):
        if not self.cam.is_connected:
            return
        auto = self.auto_expo_var.get()
        self.cam.hcam.put_AutoExpoEnable(1 if auto else 0)
        self.expo_time_slider.config(state="disabled" if auto else "normal")
        self.gain_slider.config(state="disabled" if auto else "normal")

    def _on_expo_time_changed(self, value):
        if not self.cam.is_connected or self.auto_expo_var.get():
            return
        expo_time = int(float(value))
        self.expo_time_label.config(text=str(expo_time))
        self.cam.hcam.put_ExpoTime(expo_time)
        self.cam.cam_exposure = expo_time

    def _on_gain_changed(self, value):
        if not self.cam.is_connected or self.auto_expo_var.get():
            return
        gain = int(float(value))
        self.gain_label.config(text=str(gain))
        self.cam.hcam.put_ExpoAGain(gain)
        self.cam.cam_gain = gain

    def _auto_white_balance(self):
        if self.cam.is_connected:
            self.cam.hcam.AwbOnce()

    def _on_temp_changed(self, value):
        if not self.cam.is_connected:
            return
        temp = int(float(value))
        self.temp_label.config(text=str(temp))
        self.cam.hcam.put_TempTint(temp, self.tint_var.get())

    def _on_tint_changed(self, value):
        if not self.cam.is_connected:
            return
        tint = int(float(value))
        self.tint_label.config(text=str(tint))
        self.cam.hcam.put_TempTint(self.temp_var.get(), tint)

    def _open_preview_window(self):
        """打开实时预览窗口"""
        if not self.cam.is_connected:
            messagebox.showwarning("警告", "请先连接相机")
            return

        # 启动预览
        self.cam.start_live_view(self._update_preview_in_window)
        self.prev_running = True

    def _close_preview_window(self):
        if hasattr(self, "prev_running") and self.prev_running:
            self.cam.stop_live_view()
            self.prev_running = False
        if hasattr(self, "prev_top"):
            self.prev_top.destroy()
            del self.prev_top

    def _update_preview_in_window(self, buf, width, height):
        """在窗口中更新预览图像"""
        try:
            img = Image.frombuffer('RGB', (width, height), buf, 'raw', 'BGR', 0, 1)
            img.thumbnail((800, 600))
            tk_img = ImageTk.PhotoImage(image=img)
            if hasattr(self, "prev_label"):
                self.prev_label.config(image=tk_img)
                self.prev_label.image = tk_img  # 保持引用防止被垃圾回收
        except Exception as e:
            print(f"预览更新失败: {str(e)}")

    #-------------------拍照设置-------------------
    # 修改：图像捕获方法（扫描和手动拍照共用）
    def _capture_image(self, save_path):
        """统一的图像捕获方法，确保与预览一致"""
        try:
            # 使用与预览相同的捕获回调机制
            if not self.cam.is_capturing:
                self.cam.start_capture()
        
            # 等待并获取当前图像
            start_time = time.time()
            while time.time() - start_time < 1.0:
                if self.cam.current_image:
                    width, height, buf = self.cam.current_image
                    break
                time.sleep(0.1)
            else:
                return False
        
            # 使用与预览相同的图像处理流程
            image = Image.frombytes("RGB", (width, height), buf)
            image.save(save_path)
            return True
        except Exception as e:
            print(f"拍照失败: {str(e)}")
            return False
        
    # 修改：手动拍照方法
    def _capture_photo(self):
        if not self.cam.is_connected:
            messagebox.showwarning("警告", "请先连接相机")
            return

        timestamp = time.strftime("%Y%m%d_%H%M%S")
        filename = f"manual_capture_{timestamp}.jpg"
        save_dir = self.manual_save_dir_var.get()
        os.makedirs(save_dir, exist_ok=True)
        save_path = os.path.join(save_dir, filename)

        self.capture_status.config(text="拍摄中...")
        try:
            if self._capture_image(save_path):
                self.capture_status.config(text="拍摄完成")
                messagebox.showinfo("成功", f"照片已保存至: {save_path}")
            else:
                self.capture_status.config(text="拍摄失败")
                messagebox.showerror("错误", "拍照失败")
        except Exception as e:
            self.capture_status.config(text="拍摄错误")
            messagebox.showerror("错误", f"拍照出错: {str(e)}")







    def _connect_motor(self):
        try:
            port = self.port_var.get()
            if mccard.MoCtrCard_Initial(port) == mccard.FUNRESOK:
                messagebox.showinfo("连接成功", f"已连接 {port}")
            else:
                messagebox.showerror("连接失败", "初始化失败")
        except Exception as e:
            messagebox.showerror("连接失败", str(e))

    #--------Z轴函数---------

    def _toggle_z_mode(self):
        """切换Z轴移动模式"""
    
        self.z_axis_mode = not self.z_axis_mode
        # 更新显示
        self.z_mode_var.set("单步模式" if self.z_axis_mode else "连续模式")
        messagebox.showinfo("模式切换", f"Z轴已切换到{'单步' if self.z_axis_mode else '连续'}模式")


    def _start_z_position_refresh(self):
        """启动Z轴位置定时刷新"""
        if self.z_axis.is_connected:
            self._refresh_z_position()
            # 每500ms刷新一次位置
            self.root.after(500, self._start_z_position_refresh)

    # 添加微调速度设置方法
    def _set_fine_speed(self):
        try:
            speed = float(self.fine_speed_var.get())
            if 0.1 <= speed <= 100:  # 允许0.1-100um/s的精细速度
                self.z_axis.set_fine_speed(speed)
                messagebox.showinfo("成功", f"微调速度已设置为: {speed} um/s")
            else:
                messagebox.showerror("错误", "微调速度必须在0.1~100 um/s之间")
        except ValueError:
            messagebox.showerror("错误", "请输入有效的速度值")


    def _connect_z_axis(self):
        """连接Z轴控制器"""
        if self.z_axis.is_connected:
            self.z_axis.close()
            self.z_status_var.set("未连接")
            return
    
        if self.z_axis.connect("COM4"):
            self.z_status_var.set("已连接")
            # 设置初始步长（转换为毫米）
            try:
                step_size = float(self.z_step_var.get())
                self.z_axis.set_step_size(step_size / 1000.0)
            except:
                pass
            self._refresh_z_position()
            # 启动位置刷新定时器
            self._start_z_position_refresh()
        else:
            self.z_status_var.set("连接失败")

    def _set_z_speed(self):
        try:
            speed = int(self.z_speed_var.get())
            if 0 <= speed <= 100:
                self.z_axis.set_speed(speed)
                messagebox.showinfo("成功", f"Z轴速度已设置为: {speed}")
            else:
                messagebox.showerror("错误", "速度必须在0-100之间")
        except ValueError:
            messagebox.showerror("错误", "请输入有效的整数速度值")
    
    def _set_z_step_size(self):
        """设置单步步长 - 单位为微米(μm)"""
        try:
            step_size = float(self.z_step_var.get())
            if step_size <= 0:
                messagebox.showerror("错误", "步长必须大于0")
                return
                
            # 转换为毫米(mm)后设置给Z轴控制器
            step_size_mm = step_size / 1000.0
            if self.z_axis.is_connected:
                self.z_axis.set_step_size(step_size_mm)
                messagebox.showinfo("成功", f"单步步长已设置为: {step_size}μm")
            else:
                messagebox.showwarning("警告", "请先连接Z轴")
        except ValueError:
            messagebox.showerror("错误", "请输入有效的步长数值")

    def _refresh_z_position(self):
        """刷新Z轴位置显示 - 同时显示毫米和微米"""
        if self.z_axis.is_connected:
            pos_mm = self.z_axis.get_position()
            pos_um = pos_mm * 1000  # 转换为微米
            self.z_pos_var.set(f"{pos_mm:.3f}mm / {pos_um:.0f}μm")  # 同时显示两种单位

    def _z_move_up(self):
        """Z轴上升 - 显示单位为微米(μm)"""
        if self.z_axis_mode:
            if self.z_axis.step_up():
                # 获取当前步长（毫米）并转换为微米
                step_um = self.z_axis._step_size * 1000
                self.scan_status.config(text=f"Z轴向上移动 {step_um:.1f}μm")
        else:
            if self.z_axis.move_up():
                self.scan_status.config(text="Z轴正在上升...")

    def _z_move_down(self):
        """Z轴下降 - 显示单位为微米(μm)"""
        if self.z_axis_mode:
            if self.z_axis.step_down():
                # 获取当前步长（毫米）并转换为微米
                step_um = self.z_axis._step_size * 1000
                self.scan_status.config(text=f"Z轴向下移动 {step_um:.1f}μm")
        else:
            if self.z_axis.move_down():
                self.scan_status.config(text="Z轴正在下降...")
    

    def _z_stop(self):
        """停止Z轴运动"""
        if self.z_axis.is_connected:
            if self.z_axis.stop():
                self.scan_status.config(text="Z轴已停止")
                self._refresh_z_position()
            else:
                self.scan_status.config(text="Z轴停止失败！")
        else:
            messagebox.showerror("错误", "Z轴未连接")

    def _z_seek_zero(self):
        if self.z_axis.seek_zero():
            self.scan_status.config(text="Z轴正在标零...")
            # 立即刷新位置显示
            self._refresh_z_position()

    def _z_home(self):
        """Z轴回零"""
        if self.z_axis.home():
            self.scan_status.config(text="Z轴正在回零...")
            # 启动定时器刷新位置显示
            self.root.after(1000, self._refresh_z_position)

    def _move_z_to_position(self):
        """移动Z轴到指定位置 - 支持微米输入"""
        if not self.z_axis.is_connected:
            messagebox.showerror("错误", "Z轴未连接")
            return
        
        try:
            target_input = self.z_target_var.get()
            
            # 检查输入是否包含单位标识
            if "um" in target_input.lower() or "μm" in target_input.lower():
                # 微米输入 - 提取数值部分并转换为毫米
                target_um = float(''.join(filter(str.isdigit, target_input)))
                target_pos = target_um / 1000.0
            else:
                # 默认单位为毫米
                target_pos = float(target_input)
                
            if self.z_axis.move_to_position(target_pos):
                self.scan_status.config(text=f"Z轴正在移动到 {target_pos:.3f}mm...")
                # 稍后刷新位置显示
                self.root.after(1000, self._refresh_z_position)
            else:
                messagebox.showerror("错误", "移动Z轴失败")
        except ValueError:
            messagebox.showerror("错误", "请输入有效的位置数值 (如: 0.1mm 或 100μm)")

    # 添加精细移动方法
    def _fine_move(self, direction: str):
        if not self.z_axis.is_connected:
            messagebox.showwarning("警告", "请先连接Z轴")
            return
        
        try:
            distance = float(self.fine_dist_var.get())
            if distance <= 0:
                messagebox.showerror("错误", "距离必须大于0")
                return
            
            if self.z_axis.fine_move(direction, distance):
                self.scan_status.config(text=f"Z轴精细{direction}移动 {distance}um...")
            else:
                messagebox.showerror("错误", "精细移动启动失败")
        except ValueError:
            messagebox.showerror("错误", "请输入有效的距离值")
        
    def _stop_fine_move(self):
        if self.z_axis.is_connected:
            self.z_axis.fine_move_event.set()
            self.scan_status.config(text="精细移动已停止")




    #----------------------扫描函数-----------------------
    
    def _start_scan_thread(self):
        if self.scan_in_progress:
            messagebox.showwarning("提示", "扫描已在运行")
            return
        self.scan_in_progress = True
        self.scan_status.config(text="扫描进行中...")
    
        # 获取扫描参数
        scan_params = {
            'x_step': float(self.x_step_var.get()),
            'y_step': float(self.y_step_var.get()),
            'scan_width': float(self.scan_width_var.get()),
            'scan_height': float(self.scan_height_var.get()),
            'stability_time': float(self.stability_time_var.get()),
            'sharpness_threshold': float(self.sharpness_threshold_var.get()),
            'save_dir': self.save_dir_var.get(),
            'preview': self.preview_scan_var.get()
        }
    
        threading.Thread(target=self._auto_scan, args=(scan_params,), daemon=True).start()

    def _stop_scan(self):
        self.scan_in_progress = False
        self.scan_status.config(text="扫描已停止")

    def _auto_scan(self, params):
        """带状态机控制的自动扫描算法（优化版）"""
        # 扫描状态定义
        SCAN_STATE_MOVING = 0
        SCAN_STATE_STABILIZING = 1
        SCAN_STATE_FOCUSING = 2
        SCAN_STATE_CAPTURING = 3
    
        # 计算扫描范围（转换为步数）
        max_x_steps = int(params['scan_width'] / params['x_step'])
        max_y_steps = int(params['scan_height'] / params['y_step'])
    
        # 获取起始位置
        ret, start_pos = mccard.MoCtrCard_GetAxisPos(0xFF)
        if ret != mccard.FUNRESOK:
            self.scan_status.config(text="获取起始位置失败")
            self.scan_in_progress = False
            return
    
        # 初始化扫描变量
        x, y = 0, 0
        direction = -1  # 初始方向为X轴负方向（向左）
        completed = False
        last_focus_position = None
        current_state = SCAN_STATE_MOVING
        state_start_time = time.time()
        needs_focus = False
    
        # 主扫描循环
        while self.scan_in_progress and not completed:
            # 检查超时
            if time.time() - state_start_time > 50:  # 50秒超时
                self.scan_status.config(text="状态超时，停止扫描")
                self.scan_in_progress = False
                break
        
            # 状态机处理
            if current_state == SCAN_STATE_MOVING:
                # 计算当前绝对位置（向负方向移动）
                current_x = start_pos[0] - x * params['x_step'] * abs(direction)
                current_y = start_pos[1] - y * params['y_step']

                # 移动到目标位置
                try:
                    # 移动X轴
                    mccard.MoCtrCard_MCrlAxisRelMove(0, current_x - self.x_pos, 5.0, 0.1)
                    # 移动Y轴
                    mccard.MoCtrCard_MCrlAxisRelMove(1, current_y - self.y_pos, 5.0, 0.1)
                    time.sleep(1.1)  # 等待移动完成
                
                    current_state = SCAN_STATE_STABILIZING
                    state_start_time = time.time()
                except Exception as e:
                    self.scan_status.config(text=f"移动失败: {str(e)}")
                    self.scan_in_progress = False
                    return
        
            elif current_state == SCAN_STATE_STABILIZING:
                # 获取当前实际坐标用于文件名
                ret, current_pos = mccard.MoCtrCard_GetAxisPos(0xFF)
                if ret == mccard.FUNRESOK:
                    x_mm, y_mm = round(current_pos[0], 3), round(current_pos[1], 3)
                else:
                    x_mm, y_mm = 0.0, 0.0
                
                # 使用坐标创建唯一文件名
                self.current_img_path = os.path.join(
                    params['save_dir'], 
                    f"img_{x_mm:.3f}_{y_mm:.3f}.jpg"
                )
            
                # 使用内存中的图像数据计算清晰度
                sharpness = self._get_current_sharpness()
            
                # 记录日志
                logger.info(f"位置({x},{y}) - 坐标({x_mm},{y_mm}) - 清晰度: {sharpness:.2f}")
            
                # 评估图像质量，判断是否需要调焦
                needs_focus = False
                self.focus_reason = ""
            
                # 检查清晰度
                if sharpness < params['sharpness_threshold']:
                    needs_focus = True
                    self.focus_reason = f"清晰度低({sharpness:.2f}<{params['sharpness_threshold']})"
            
                # 检查距离上次调焦的位置
                if last_focus_position and self._distance_from_last_focus(last_focus_position) < 1.0:
                    needs_focus = False
                    if self.focus_reason:
                        self.focus_reason += "但距离上次调焦位置太近"
            
                if needs_focus:
                    current_state = SCAN_STATE_FOCUSING
                    state_start_time = time.time()
                else:
                    current_state = SCAN_STATE_CAPTURING
                    state_start_time = time.time()
        
            elif current_state == SCAN_STATE_FOCUSING:
                # 执行调焦
                self.scan_status.config(text=f"位置({x},{y}) - {self.focus_reason}，开始调焦...")
                last_focus_position = (self.x_pos, self.y_pos)  # 记录调焦位置

                # 执行同步调焦（优化实现）
                if self._auto_focus_sync():
                    current_state = SCAN_STATE_CAPTURING
                    state_start_time = time.time()
                else:
                    # 调焦失败，跳过此点
                    current_state = SCAN_STATE_CAPTURING
                    state_start_time = time.time()
    
            elif current_state == SCAN_STATE_CAPTURING:
                # 保存图像
                if self._capture_image(self.current_img_path):
                    # 实时预览
                    if params['preview']:
                        self._update_scan_preview(self.current_img_path)
                
                    # 更新扫描状态
                    status_text = (
                        f"扫描进度: X:{x}/{max_x_steps} Y:{y}/{max_y_steps} | "
                        f"方向: {'←' if direction < 0 else '→'}"
                    )
                    if needs_focus:
                        status_text += f" | {self.focus_reason}"
                    self.scan_status.config(text=status_text)

                    # 蛇形走法逻辑
                    if direction < 0:  # 当前向左移动
                        if x > 0:  # 还未到达左边界
                            x -= 1
                        else:  # 到达左边界，换行
                            direction = 1  # 改为向右移动
                            y += 1
                    else:  # 当前向右移动
                        if x < max_x_steps:  # 还未到达右边界
                            x += 1
                        else:  # 到达右边界，换行
                            direction = -1  # 改为向左移动
                            y += 1
                
                    # 检查Y轴是否完成扫描
                    if y > max_y_steps:
                        completed = True
                
                    # 重置状态
                    current_state = SCAN_STATE_MOVING
                    state_start_time = time.time()
                else:
                    self.scan_status.config(text="拍照失败")
                    self.scan_in_progress = False
    
        # 扫描完成处理
        if completed:
            self.scan_status.config(text=f"扫描完成! 共采集 {y * max_x_steps + x} 张图像")
        else:
            self.scan_status.config(text="扫描已停止")
    
        self.scan_in_progress = False


    def _auto_focus_sync(self):
        """同步自动调焦实现（带自适应步长优化）"""
        if not self.cam.is_connected or not self.z_axis.is_connected:
            return False

        # 定义调焦状态
        STATE_MOVE = 0
        STATE_CAPTURE = 1
        STATE_CALCULATE = 2
        STATE_DECIDE = 3

        try:
            # 获取用户设置的自动调焦参数
            base_step_size = float(self.af_step_var.get())
            scan_range = float(self.af_range_var.get())
        
            # 获取当前位置
            start_pos = self.z_axis.get_position() * 1000  # 转换为微米
        
            # 调焦过程控制变量
            state = STATE_MOVE
            current_index = 0
            best_score = -1
            best_pos = start_pos
            move_target = start_pos
            last_captured_image = None
        
            # 自适应扫描参数
            coarse_step = base_step_size * 2  # 粗调步长
            fine_step = base_step_size        # 精调步长
            adaptive_mode = False             # 是否进入自适应模式
            peak_detected = False             # 是否检测到清晰度峰值
            scores = []                       # 存储所有清晰度分数
            positions = []                    # 存储所有位置
            direction_changes = 0            # 方向变化次数计数器
            min_step = max(0.1, base_step_size * 0.5)  # 最小步长限制
        
            # 计算扫描点数（先使用粗调步长）
            samples = int(scan_range / coarse_step) + 1
        
            # 状态机主循环
            while current_index < samples:
                if not self.scan_in_progress:  # 检查扫描是否被中止
                    self.scan_status.config(text="调焦中断")
                    return False
            
                if state == STATE_MOVE:
                    # 计算目标位置 (μm)
                    if adaptive_mode:
                        # 自适应扫描阶段使用精细步长
                        step = fine_step
                    else:
                        # 普通扫描阶段使用粗调步长
                        step = coarse_step
                
                    move_target = start_pos - scan_range/2 + current_index * step
                    target_mm = move_target / 1000

                    # 移动Z轴
                    if self.z_axis.move_to_position(target_mm):
                        self.scan_status.config(text=f"调焦: 移动至 {move_target:.1f}μm")
                        # 等待移动完成（最多10秒）
                        state_start_time = time.time()
                        state = STATE_CAPTURE
                    else:
                        # 移动失败，跳过此位置
                        current_index += 1
                        state = STATE_MOVE

                elif state == STATE_CAPTURE:
                    # 检查是否移动完成或超时
                    if self.z_axis.is_move_complete():
                        # 额外等待稳定时间（根据步长动态调整）
                        stability_time = min(0.3, max(0.05, 0.15 * (step / base_step_size)))
                        time.sleep(stability_time)
                    
                        # 捕获图像
                        last_captured_image = self.cam.capture(timeout=0.5)
                        state = STATE_CALCULATE
                    elif time.time() - state_start_time > 10.0:  # 10秒超时
                        self.scan_status.config(text=f"移动超时: {move_target:.1f}μm")
                        current_index += 1
                        state = STATE_MOVE
                    # 否则继续等待

                elif state == STATE_CALCULATE:
                    if last_captured_image:
                        width, height, buf = last_captured_image
                        # 计算清晰度
                        score = self._calculate_focus_score(buf, width, height)

                        # 记录所有分数和位置
                        scores.append(score)
                        positions.append(move_target)
                
                        # 更新最佳位置
                        if score > best_score:
                            best_score = score
                            best_pos = move_target
                    
                        # 更新状态
                        self.scan_status.config(
                            text=f"调焦: {current_index+1}/{samples} | "
                                 f"位置: {move_target:.1f}μm | "
                                 f"清晰度: {score:.2f} | "
                                 f"最佳: {best_pos:.1f}μm"
                        )
                
                    # 进入自适应决策状态
                    state = STATE_DECIDE

                elif state == STATE_DECIDE:
                    # 1. 步长自适应调整（避免过冲）
                    if len(scores) >= 4 and not adaptive_mode:
                        # 当连续两次清晰度下降时，缩小步长
                        if scores[-1] < scores[-2] and scores[-2] < scores[-3]:
                            coarse_step = max(min_step, coarse_step * 0.7)  # 缩小30%
                            samples = int(scan_range / coarse_step) + 1
                            direction_changes += 1
                
                    # 2. 峰值检测（更严格的条件）
                    if (len(scores) >= 5 and 
                        scores[-3] > scores[-4] and 
                        scores[-3] > scores[-2] and 
                        scores[-2] > scores[-1] and
                        not adaptive_mode):
                    
                        # 检测到清晰度峰值
                        peak_detected = True
                    
                        # 计算清晰度梯度
                        gradient = (scores[-3] - scores[-4]) / coarse_step
                    
                        # 动态调整精调范围（梯度越大范围越小）
                        adaptive_range = min(
                            base_step_size * 6,  # 最大范围
                            max(
                                base_step_size * 2,  # 最小范围
                                base_step_size * (4 - gradient * 10)  # 梯度影响
                            )
                        )
                    
                        # 切换到自适应模式
                        adaptive_mode = True
                        self.scan_status.config(text=f"检测到峰值，进入精调模式 (范围: ±{adaptive_range/2:.1f}μm)")

                        # 重置扫描参数
                        current_index = 0
                        scan_range = adaptive_range
                        start_pos = positions[-3] - adaptive_range/2  # 从峰值前开始
                    
                        # 重新计算采样点
                        samples = int(scan_range / fine_step) + 1
                        state = STATE_MOVE
                        continue
                        
                    # 3. 提前终止检测（清晰度持续下降）
                    if len(scores) >= 5 and not adaptive_mode and not peak_detected:
                        # 检查是否连续下降
                        if all(scores[i] > scores[i+1] for i in range(len(scores)-4, len(scores)-1)):
                            self.scan_status.config(text="清晰度持续下降，提前终止扫描")
                            break
                
                    # 4. 方向变化限制（防止震荡）
                    if direction_changes >= 3:
                        self.scan_status.config(text="方向变化过多，终止扫描")
                        break
                
                    # 移动到下一个位置
                    current_index += 1
                    state = STATE_MOVE

            # 5. 最终微调（亚步长补偿）
            if best_score > 0:
                # 在最佳位置前后进行微调
                test_positions = [
                    best_pos,  # 原始最佳位置
                    best_pos + base_step_size / 2,  # 向前半步步长
                    best_pos - base_step_size / 2   # 向后半步步长
                ]
            
                # 测试微调位置
                best_pos_final = best_pos
                best_score_final = best_score

                for test_pos in test_positions:
                    if self.z_axis.move_to_position(test_pos / 1000):
                        self.z_axis.wait_until_move_complete(2.0)
                        time.sleep(0.3)  # 等待稳定
                    
                        # 捕获图像并计算清晰度
                        img_data = self.cam.capture(timeout=0.5)
                        if img_data:
                            width, height, buf = img_data
                            test_score = self._calculate_focus_score(buf, width, height)
                        
                            # 更新最佳位置
                            if test_score > best_score_final:
                                best_score_final = test_score
                                best_pos_final = test_pos

                best_pos = best_pos_final
                self.scan_status.config(text=f"微调完成，最终位置: {best_pos:.1f}μm (清晰度: {best_score}→{best_score_final:.2f})")

            # 最终状态：移动到最佳位置
            if best_score_final > 0:
                self.scan_status.config(text=f"移动到最佳位置: {best_pos:.1f}μm")
                self.z_axis.move_to_position(best_pos / 1000)
                # 等待移动完成
                self.z_axis.wait_until_move_complete(5.0)
                return True
    
            return False
    
        except Exception as e:
            logger.error(f"自动调焦错误: {e}")
            return False
            
    def _needs_focus(self, sharpness, threshold, last_focus_pos):
        """判断是否需要调焦"""
        # 清晰度低于阈值
        if sharpness < threshold:
            return True
        
        # 检查距离上次调焦的位置
        if last_focus_pos and self._distance_from_last_focus(last_focus_pos) > 2.0:  # 2mm以上才需要重新调焦
            return True
        
        return False

    def _distance_from_last_focus(self, last_focus_pos):
        """计算与上次调焦位置的距离（毫米）"""
        if not last_focus_pos:
            return float('inf')  # 无穷大，表示需要调焦
        
        current_pos = (self.x_pos, self.y_pos)
        return math.sqrt((current_pos[0] - last_focus_pos[0])**2 + 
                         (current_pos[1] - last_focus_pos[1])**2)

    def _update_scan_preview(self, img_path):
        """更新扫描预览"""
        try:
            img = Image.open(img_path)
            img.thumbnail((400, 300))
            photo = ImageTk.PhotoImage(img)
            self.scan_preview_label.configure(image=photo)
            self.scan_preview_label.image = photo
        except Exception as e:
            print(f"预览更新失败: {str(e)}")

    def _is_valid_image(self, path: str):
        """使用边缘检测判断图像是否有效（非边界）"""
        try:
            img = cv2.imread(path, cv2.IMREAD_GRAYSCALE)
            if img is None:
                return False, 0.0
        
            # 使用Canny边缘检测
            edges = cv2.Canny(img, 100, 200)
        
            # 计算边缘密度（边缘像素占比）
            edge_pixels = cv2.countNonZero(edges)
            total_pixels = img.size
            edge_density = edge_pixels / total_pixels
        
            # 设定阈值，低于阈值则认为是边界（无效）
            return edge_density > 0.05, edge_density

        except Exception as e:
            print(f"边界识别错误: {e}")
            return False, 0.0
        
    def _get_current_sharpness(self):
        """获取当前图像的清晰度分数"""
        if self.cam.current_image:
            width, height, buf = self.cam.current_image
            return self._calculate_focus_score(buf, width, height)
        return -1

    def _calculate_focus_score(self, img_data, width, height):
        """计算图像清晰度分数（拉普拉斯算子方差）"""
        try:
            # 将图像数据转换为NumPy数组
            img = np.frombuffer(img_data, dtype=np.uint8)
            img = img.reshape((height, width, 3))
            gray = cv2.cvtColor(img, cv2.COLOR_BGR2GRAY) if img.ndim == 3 else img
    
            # 使用拉普拉斯算子计算清晰度
            laplacian = cv2.Laplacian(gray, cv2.CV_64F)
            return np.var(laplacian)
    
        except Exception:
            return 0

    def _start_analysis_thread(self):
        if self.analysis_in_progress:
            messagebox.showwarning("提示", "分析已在运行")
            return
        try:
            conf_th = float(self.conf_var.get())
            if not (0 <= conf_th <= 1):
                raise ValueError
        except:
            messagebox.showerror("错误", "置信度阈值需在 0~1 之间")
            return

        cls_map = {"monolayer": 1, "few-layer": 2, "multilayer": 3}
        self.target_class_id = cls_map[self.layer_var.get()]
        self.in_dir = self.input_dir_var.get()
        self.out_dir = self.output_dir_var.get()
        os.makedirs(self.out_dir, exist_ok=True)

        self.analysis_in_progress = True
        self.analyze_btn.config(state="disabled")
        self.analysis_status.config(text="分析进行中...")
        self.abort_flag = [True]
        threading.Thread(target=self._run_analysis_wrapper, daemon=True).start()

    def _run_analysis_wrapper(self):
        run_analysis(self.in_dir, self.out_dir, self.mag_var.get(), self.conf_var.get(),
                    self.size_var.get(), self.target_class_id, self.progress_var,
                    self.analysis_status, self.results_tree, self.abort_flag)
        self._finish_analysis(os.path.join(self.out_dir, "analysis_results.csv"))

    def _stop_analysis(self):
        self.abort_flag[0] = False
        self.analysis_in_progress = False
        self.analysis_status.config(text="分析已停止")
        self.analyze_btn.config(state="normal")

    def _finish_analysis(self, csv_path):
        defect_count = len(self.results_tree.get_children())
        status_text = f"分析完成 | 共检测 {defect_count} 处缺陷 | 结果保存至: {csv_path}"
        self.analysis_status.config(text=status_text)
        messagebox.showinfo(
            "分析完成",
            f"图像分析处理已完成！\n\n"
            f"▪ 检测缺陷: {defect_count} 处\n"
            f"▪ 结果文件: {csv_path}")
        self.analyze_btn.config(state="normal")
        self.analysis_in_progress = False

    def _delete_selected_results(self):
        selected = self.results_tree.selection()
        if not selected:
            messagebox.showinfo("提示", "请先选择要删除的结果")
            return
        files = set()
        for item in selected:
            vals = self.results_tree.item(item, 'values')
            if len(vals) >= 9:
                for p in (vals[7], vals[8]):
                    if p:
                        files.add(p)
        if messagebox.askyesno("确认删除", f"确定删除选中的 {len(selected)} 条结果？"):
            for item in selected:
                self.results_tree.delete(item)
            for fp in files:
                try:
                    if os.path.exists(fp):
                        os.remove(fp)
                except:
                    pass
            messagebox.showinfo("完成", "已删除选中的结果及相关图像文件")

    def _export_results_to_csv_and_images(self):
        if not self.results_tree.get_children():
            messagebox.showwarning("警告", "没有可导出的结果")
            return
        export_dir = filedialog.askdirectory(initialdir=self.results_dir, title="选择导出文件夹")
        if not export_dir:
            return
        try:
            os.makedirs(export_dir, exist_ok=True)
            cols = [c for c in self.results_tree["columns"] if self.results_tree.column(c, "width") > 0]
            headers = [self.results_tree.heading(c)["text"] for c in cols]
            csv_path = os.path.join(export_dir, os.path.basename(export_dir) + ".csv")
            files_to_copy = set()
            rows = []
            for item in self.results_tree.get_children():
                vals = list(self.results_tree.item(item, 'values'))
                files_to_copy.update([vals[7], vals[8]])
                rows.append([vals[self.results_tree["columns"].index(c)] for c in cols])
            with open(csv_path, 'w', newline='', encoding='utf-8-sig') as f:
                writer = csv.writer(f)
                writer.writerow(headers)
                writer.writerows(rows)
            for fp in files_to_copy:
                if fp and os.path.exists(fp):
                    shutil.copy2(fp, os.path.join(export_dir, os.path.basename(fp)))
            messagebox.showinfo("导出成功", f"结果已导出到:\n{export_dir}")
        except Exception as e:
            messagebox.showerror("导出失败", str(e))

    def _clear_results(self):
        if not self.results_tree.get_children():
            messagebox.showinfo("提示", "结果列表已为空")
            return
        if messagebox.askyesno("确认清空", "确定要清空所有结果吗？"):
            files = set()
            for item in self.results_tree.get_children():
                vals = self.results_tree.item(item, 'values')
                if len(vals) >= 9:
                    files.update([vals[7], vals[8]])
            for item in self.results_tree.get_children():
                self.results_tree.delete(item)
            for fp in files:
                try:
                    if os.path.exists(fp):
                        os.remove(fp)
                except:
                    pass
            messagebox.showinfo("完成", "已清空所有结果及相关图像文件")

    def _import_results(self):
        import_dir = filedialog.askdirectory(initialdir=self.results_dir, title="选择导入文件夹")
        if not import_dir:
            return
        csv_files = glob.glob(os.path.join(import_dir, "*.csv"))
        if not csv_files:
            messagebox.showerror("导入失败", "未找到CSV文件")
            return
        csv_path = csv_files[0]
        try:
            with open(csv_path, 'r', encoding='utf-8-sig') as f:
                reader = csv.reader(f)
                next(reader)
                for item in self.results_tree.get_children():
                    self.results_tree.delete(item)
                for row in reader:
                    if len(row) < 7:
                        continue
                    filename = row[0]
                    orig_path = os.path.join(import_dir, filename)
                    result_path = os.path.join(import_dir, filename.replace('.jpg', '_result.png'))
                    self.results_tree.insert("", "end", values=(
                        filename, row[1], row[2], row[3], row[4], row[5], row[6],
                        orig_path, result_path))
            messagebox.showinfo("导入成功", f"已导入 {len(self.results_tree.get_children())} 条结果")
        except Exception as e:
            messagebox.showerror("导入失败", str(e))
    #------------------目录浏览-------------------
    # 新增：手动拍照目录浏览
    def _browse_manual_save_dir(self):
        d = filedialog.askdirectory(initialdir=self.manual_save_dir_var.get())
        if d:
            self.manual_save_dir_var.set(d)
    def _browse_save_dir(self):
        d = filedialog.askdirectory()
        if d:
            self.save_dir_var.set(d)
            self.save_dir = d

    def _browse_input_dir(self):
        d = filedialog.askdirectory()
        if d:
            self.input_dir_var.set(d)

    def _browse_output_dir(self):
        d = filedialog.askdirectory()
        if d:
            self.output_dir_var.set(d)
            self.results_dir = d

    def _show_selected_image(self, event):
        selection = self.results_tree.selection()
        if not selection:
            return
        try:
            vals = self.results_tree.item(selection[0], 'values')
            path = vals[8] if vals[8] and os.path.exists(vals[8]) else vals[7]
            if not path or not os.path.exists(path):
                return
            img = PILImage.open(path)
            img.thumbnail((600, 400))
            photo = ImageTk.PhotoImage(img)
            self.image_label.configure(image=photo)
            self.image_label.image = photo
        except:
            pass

    # --------------------自动调焦----------------------



    def _auto_focus(self):
            """自动对焦菜单"""
            if not self.cam.is_connected:
                messagebox.showwarning("警告", "请先连接相机")
                return
        
            # 创建菜单让用户选择调焦方式
            menu = Menu(self.root, tearoff=0)
            menu.add_command(label="相机自动对焦", command=self._run_camera_auto_focus)
            menu.add_command(label="Z轴自动调焦", command=self._auto_focus_with_z)
        
            # 在按钮位置显示菜单
            try:
                menu.tk_popup(self.root.winfo_pointerx(), self.root.winfo_pointery())
            finally:
                menu.grab_release()

    def _run_camera_auto_focus(self):
            """使用相机内置的自动对焦功能"""
            self.capture_status.config(text="对焦中...")
            try:
                if self.cam.auto_focus():
                    self.capture_status.config(text="对焦完成")
                    messagebox.showinfo("成功", "自动对焦完成")
                else:
                    self.capture_status.config(text="对焦失败")
                    messagebox.showerror("错误", "自动对焦失败")
            except Exception as e:
                self.capture_status.config(text="对焦错误")
                messagebox.showerror("错误", f"自动对焦出错: {str(e)}")

    def _auto_focus_with_z(self, suppress_message=False):
        """使用Z轴进行自动调焦，添加 suppress_message 参数控制消息显示"""
        if not self.cam.is_connected or not self.z_axis.is_connected:
            if not suppress_message:  # 只在需要时显示警告
                messagebox.showwarning("警告", "请先连接相机和Z轴")
            return

        # 设置自动对焦参数
        start_pos = self.z_axis.get_position() * 1000  # 当前位置(微米)
        # 获取用户设置的自动调焦参数
        step_size = float(self.af_step_var.get())
        scan_range = float(self.af_range_var.get())
        samples = int(scan_range / step_size) + 1

        self.auto_focus_running = True
        if not suppress_message:  # 只在需要时更新状态
            self.capture_status.config(text="自动调焦中...")

        # 创建调焦线程，传递 suppress_message 参数
        threading.Thread(target=self._run_auto_focus, 
                    args=(start_pos, scan_range, step_size, samples, suppress_message), 
                    daemon=True).start()

    def _run_auto_focus(self, start_pos, scan_range, step_size, samples,suppress_message=False):
        """执行自动调焦的线程函数"""
        try:
            # 1. 调整调焦参数 (单位: μm)
            scan_range = min(scan_range, 3000)  # 最大扫描范围限制为3000μm
            step_size = max(step_size, 0.1)    # 最小步长限制为0.5μm
            min_pos = start_pos - scan_range/2
            max_pos = start_pos + scan_range/2
            actual_range = max_pos - min_pos
            samples = int(actual_range / step_size) + 1

            # 2. 调焦过程
            focus_positions = []
            focus_scores = []
            best_score = -1
            best_pos = start_pos

            for i in range(samples):
                if not self.auto_focus_running:
                    break

                # 计算目标位置 (μm)
                current_target = min_pos + i * step_size
                target_mm = current_target / 1000

                # 移动并等待完成
                if self.z_axis.move_to_position(target_mm):
                    # 等待移动完成（最多10秒）
                    if not self.z_axis.wait_until_move_complete(10.0):
                        self.root.after(0, lambda: self.capture_status.config(
                            text=f"移动超时: {target_mm}mm"))
                        continue
                        
                    # 额外等待稳定时间
                    time.sleep(0.2)
                else:
                    self.root.after(0, lambda: self.capture_status.config(
                        text=f"移动失败: {target_mm}mm"))
                    continue

                # 捕获图像
                img_data = self.cam.capture(timeout=1.0)
                if not img_data:
                    continue

                # 计算清晰度
                width, height, buf = img_data
                score = self._calculate_focus_score(buf, width, height)

                # 记录数据
                focus_positions.append(current_target)
                focus_scores.append(score)

                # 更新最佳位置
                if score > best_score:
                    best_score = score
                    best_pos = current_target

                # 实时更新UI
                progress = (i + 1) / samples * 100
                self.root.after(0, lambda p=progress: self.progress_var.set(p))
                status_text = (
                    f"调焦进度: {i+1}/{samples} | "
                    f"位置: {current_target:.1f}μm | "
                    f"清晰度: {score:.2f} | "
                    f"最佳: {best_pos:.1f}μm({best_score:.2f})"
                )
                self.root.after(0, lambda t=status_text: self.capture_status.config(text=t))

            # 3. 移动到最佳位置
            if focus_scores and self.auto_focus_running:
                self.z_axis.move_to_position(best_pos / 1000)
                final_text = (
                    f"调焦完成! 最佳位置: {best_pos:.1f}μm\n"
                    f"清晰度: {best_score:.2f} (范围:{min_pos:.1f}-{max_pos:.1f}μm)"
                )
                if not suppress_message:  # 仅在非扫描模式下显示消息
                    self.root.after(0, lambda: messagebox.showinfo("自动调焦", final_text))
            else:
                self.root.after(0, lambda: self.capture_status.config(text="调焦已取消"))

        except Exception as e:
            error_msg = f"自动调焦错误: {str(e)}"
            self.root.after(0, lambda: self.capture_status.config(text=error_msg))
            self.root.after(0, lambda: messagebox.showerror("调焦错误", error_msg))
            logger.exception("自动调焦异常")
    
        finally:
            self.auto_focus_running = False
            self.root.after(0, lambda: self.progress_var.set(0))
            # 恢复相机设置
            if self.cam.is_connected:
                self.cam.hcam.put_AutoExpoEnable(1)  # 恢复自动曝光

    def _calculate_focus_score(self, img_data, width, height):
            """计算图像清晰度分数"""
            try:
                # 将图像数据转换为NumPy数组
                img = np.frombuffer(img_data, dtype=np.uint8)
                img = img.reshape((height, width, 3))
                gray = cv2.cvtColor(img, cv2.COLOR_BGR2GRAY) if img.ndim == 3 else img
        
                # 使用拉普拉斯算子计算清晰度
                laplacian = cv2.Laplacian(gray, cv2.CV_64F)
                return np.var(laplacian)
        
            except Exception:
                return 0





    def _show_preview(self):
        self._open_preview_window()

    def _update_coord_loop(self):
        while True:
            try:
                ret, pos = mccard.MoCtrCard_GetAxisPos(0xFF)
                if ret == mccard.FUNRESOK:
                    self.x_pos, self.y_pos, self.z_pos = pos[0], pos[1], pos[2]
                self.root.after(0, lambda: self.coord_display.config(
                    text=f"X: {self.x_pos:.2f}  Y: {self.y_pos:.2f}  Z: {self.z_pos:.2f}"))
                
                # 添加Z轴位置更新
                if self.z_axis.is_connected:
                    self.root.after(0, self._refresh_z_position)
                    
            except Exception as e:
                logger.error(f"位置更新错误: {e}")
            finally:
                time.sleep(0.5)

    # 添加Z轴状态显示
    def _update_z_status(self):
        """更新Z轴状态显示"""
        if self.z_axis.is_connected:
            pos_mm = self.z_axis.get_position()
            pos_um = pos_mm * 1000
            self.z_pos_var.set(f"{pos_mm:.3f}mm / {pos_um:.0f}μm")
            
            # 添加移动状态显示
            if self.z_axis.is_move_complete():
                move_status = "就绪"
                color = "green"
            else:
                move_status = "移动中..."
                color = "orange"
                
            self.z_move_status.config(text=move_status, foreground=color)
            
        # 每隔500ms更新一次
        self.root.after(500, self._update_z_status)

    #------------------XY轴移动----------------------
    def _move_to_selected_position(self):
        """移动到选定的图片坐标位置"""
        selection = self.results_tree.selection()
        if not selection:
            messagebox.showwarning("提示", "请先选择结果")
            return
    
        try:
            vals = self.results_tree.item(selection[0], 'values')
        
            # 直接从结果树的值中获取坐标
            # 列顺序: [文件名, X坐标, Y坐标, 类别, 置信度, 尺寸, 位置, 原始路径, 结果路径]
            x_str = vals[1]  # X坐标字符串 (如 "5.250 mm")
            y_str = vals[2]  # Y坐标字符串 (如 "3.140 mm")
        
            # 提取数值部分
            try:
                x_pos = float(x_str.split()[0])  # 提取"5.250"
                y_pos = float(y_str.split()[0])  # 提取"3.140"
            except ValueError:
                # 添加错误处理，防止格式异常
                messagebox.showerror("错误", "坐标格式无效")
                return
        
            # 移动到坐标位置
            self._move_to_absolute_position(x_pos, y_pos)
            messagebox.showinfo("成功", f"已移动到坐标: X={x_pos:.3f}, Y={y_pos:.3f}")
    
        except Exception as e:
            messagebox.showerror("错误", f"移动失败: {str(e)}")
            
    def _move_to_absolute_position(self, target_x, target_y):
        """移动到绝对坐标位置"""
        # 获取当前位置
        current_x = self.x_pos
        current_y = self.y_pos
    
        # 计算相对移动距离
        dx = target_x - current_x
        dy = target_y - current_y
    
        # 移动X轴
        if abs(dx) > 0.001:
            direction = 1 if dx > 0 else -1
            self._move_axis(0, direction, abs(dx))
    
        # 移动Y轴
        if abs(dy) > 0.001:
            direction = 1 if dy > 0 else -1
            self._move_axis(1, direction, abs(dy))    

#----------------XY轴-----------------


    def _home_xyz_and_reset(self):
        try:
            for ax in range(2):
                mccard.MoCtrCard_SeekZero(ax, 2.0, 0.1)
            time.sleep(3)
            for ax in range(2):
                mccard.MoCtrCard_ResetCoordinate(ax, 0.0)
            messagebox.showinfo("完成", "XY 已回零并置零")
        except Exception as e:
            messagebox.showerror("错误", f"一键回零失败：{e}")

    def _move_axis(self, axis: int, direction: int, distance=None):
        """移动指定轴，支持设置移动距离"""
        try:
            step = float(self.step_entry.get()) if distance is None else distance
            ret = mccard.MoCtrCard_MCrlAxisRelMove(axis, direction * step, 5.0, 0.1)
            if ret != mccard.FUNRESOK:
                messagebox.showerror("错误", "移动失败")
        except Exception as e:
            messagebox.showerror("错误", str(e))

    def _home_axis(self, axis: int):
        try:
            mccard.MoCtrCard_SeekZero(axis, 2.0, 0.1)
        except Exception as e:
            messagebox.showerror("错误", str(e))

    def _emergency_stop(self):
        try:
            for ax in range(3):
                mccard.MoCtrCard_EmergencyStopAxisMov(ax)
            self.z_axis.stop()
            messagebox.showinfo("急停", "已急停所有轴")
        except Exception as e:
            messagebox.showerror("错误", str(e))