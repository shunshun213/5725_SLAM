#!/usr/bin/env python3
"""遥控测试（无避障）：等同 src/main.py --no-safety，其余选项原样透传。

  .venv/bin/python tests/teleop_no_safety.py              # SLAM + 网页 + SSH 键盘，不避障
  .venv/bin/python tests/teleop_no_safety.py --no-slam    # 只遥控 + 看雷达

不避障 = 不按前 / 后扇区距离减速或拦截，雷达无数据也不停车。
仍保留：网页按住才走（0.3 s 收不到指令即停）、急停按钮 / 键盘 x、Ctrl-C / q 退出停车、
pigpiod 看门狗（Python 卡死 / kill -9 时 0.75 s 内停车）。
第一次跑先把车轮架空；默认占空比上限 config.MAIN_MAX_DUTY，可用 --max-duty 调。
"""
import os
import sys

ROOT = os.path.join(os.path.dirname(os.path.abspath(__file__)), "..")
sys.path.insert(0, os.path.join(ROOT, "src"))

if "--no-safety" not in sys.argv:
    sys.argv.append("--no-safety")

import main  # noqa: E402

if __name__ == "__main__":
    main.main()
