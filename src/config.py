# -*- coding: utf-8 -*-
"""
全局常量、路径、配置
"""
import os

# ---------- 模型 ----------
SCRIPT_DIR = os.path.dirname(os.path.abspath(__file__))
ROOT_DIR = SCRIPT_DIR
LOGS_DIR = os.path.join(ROOT_DIR, "logs", "inspect")
os.makedirs(LOGS_DIR, exist_ok=True)

# ---------- 类别 ----------
class_names = ['BG', 'thin', 'few', 'thick']

# ---------- 权重 ----------
BEP_MODEL_PATH = r'D:\Dr.Li\MAG\tdmms_DL\weights\graphene_mask_rcnn_tdm_0120.h5'

# ---------- 默认目录 ----------
DEFAULT_SAVE_DIR = r"D:\Dr.Li\data\images\batch1"
DEFAULT_RESULTS_DIR = r"D:\Dr.Li\data\results"