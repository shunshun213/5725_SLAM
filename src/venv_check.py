"""入口脚本用：如果不是用项目 .venv 的 Python 启动（例如直接 `python src/main.py`），
自动换成 .venv/bin/python 重新执行，免得找不到 BreezySLAM。"""
import os
import sys

ROOT = os.path.realpath(os.path.join(os.path.dirname(os.path.abspath(__file__)), ".."))
VENV = os.path.join(ROOT, ".venv")


def ensure_venv():
    vpy = os.path.join(VENV, "bin", "python")
    if not os.path.exists(vpy) or os.environ.get("SLAM_VENV_REEXEC"):
        return
    if os.path.realpath(sys.prefix) == VENV:
        return
    print(f"（当前不是项目 .venv 的 Python，切换到 {vpy}）", flush=True)
    os.environ["SLAM_VENV_REEXEC"] = "1"
    os.execv(vpy, [vpy] + sys.argv)
