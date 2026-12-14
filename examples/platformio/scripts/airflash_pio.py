# PlatformIO extra_scripts: 在上传前后驱动 AirFlash 的 EN/IO0 时序。
#
# PlatformIO 走 socket:// 时 DTR/RTS 传不到目标, 所以:
#   上传前 -> airflash boot  (目标进下载模式)
#   上传后 -> airflash reset (目标复位跑新固件)
import subprocess

Import("env")  # noqa: F821  (PlatformIO 注入)

AIRFLASH = env.GetProjectOption("custom_airflash_bin", "airflash")
HOST = env.GetProjectOption("custom_airflash_host", "airflash.local")


def _run(*args):
    cmd = [AIRFLASH, "--host", HOST] + list(args)
    result = subprocess.run(cmd, capture_output=True, text=True)
    out = (result.stdout + result.stderr).strip()
    if out:
        print("[airflash] " + out.replace("\n", " | "))
    return result.returncode == 0


def before_upload(source, target, env):
    if not _run("boot"):
        raise RuntimeError("airflash: failed to put target into download mode")


def after_upload(source, target, env):
    _run("reset")


env.AddPreAction("upload", before_upload)
env.AddPostAction("upload", after_upload)
