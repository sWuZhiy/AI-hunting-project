#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
入口脚本
"""
import tkinter as tk
from ui.gui import IntegratedApp

if __name__ == "__main__":
    root = tk.Tk()
    IntegratedApp(root)
    root.mainloop()