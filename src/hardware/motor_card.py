# -*- coding: utf-8 -*-
"""
电机控制卡包装（兼容 Dummy）
"""
try:
    from pyMcc import MoCtrlCard
    mccard = MoCtrlCard()
except ImportError:
    class Dummy:
        FUNRESOK = 0
        def MoCtrCard_Initial(self, *_): return 0
        def MoCtrCard_MCrlAxisRelMove(self, *_): return 0
        def MoCtrCard_GetAxisPos(self, *_): return (0, [0.0, 0.0, 0.0])
        def MoCtrCard_SeekZero(self, *_): pass
        def MoCtrCard_EmergencyStopAxisMov(self, *_): pass
        def MoCtrCard_ResetCoordinate(self, *_): pass
    mccard = Dummy()