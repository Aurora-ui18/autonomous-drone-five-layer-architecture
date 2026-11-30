# -*- coding: utf-8 -*-
"""pytest 启动配置：让 tests/ 能直接 import 通用层模块。

通用层（scripts/common/）不依赖 ROS，因此这些测试在 Windows / 无 ROS 环境
下也能全部跑通——这正是「通用层 = 零依赖内核」这条契约的可执行形式。
"""
import os
import sys

_REPO_ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
_COMMON_DIR = os.path.join(_REPO_ROOT, "src", "uav_mavlink_pkg", "scripts", "common")

if _COMMON_DIR not in sys.path:
    sys.path.insert(0, _COMMON_DIR)
