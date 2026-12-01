# -*- coding: utf-8 -*-
"""JAKA Zu12 按文件排列顺序执行从外到内的绝对关节定点运动。

预览（不加载 SDK、不连接机器人）：python jaka_point_motion.py
实机：python jaka_point_motion.py --execute
只读SDK诊断：python jaka_point_motion.py --diagnose
仅自动上电/使能，不执行轨迹：python jaka_point_motion.py --enable-only
调速：运行前修改本文件顶部 ACTION_SETTINGS 中对应段的参数。
运行时按预设参数连续执行，不要求中途输入。
程序按需自动调用power_on()上电、enable_robot()使能，确认状态后开始运动。
就绪状态统一读取get_robot_status()；get_robot_state()只在诊断中展示，避免接口反馈不一致。
关节速度统一控制本段六轴运动，不是独立的TCP平移速度或姿态旋转速度。

SDK: https://www.jaka.com/docs/documents/SDK172/zh/Python.html
核对接口: https://www.jaka.com/docs/documents/SDK/Python.html
joint_move(joint_pos, move_mode, is_block, speed)，关节角及速度用 rad、rad/s。
严格按文件从上到下执行，时间戳仅作点位标识，不排序、不重现采集间隔。
所有段使用关节插补，TCP 不走直线。
不额外插入抬升点或拆分旋转/平移，因为文件没有给出中间空间和障碍物信息。
特别注意第3→4点 J5 约 +203.422°，保留原始圈数，不按最短角度取模。
起始位置到第1点的路径也须现场核对。工具2和用户坐标系0的定义应与示教时一致。
Ctrl+C 会尝试 motion_abort；网络故障时无法保证停止，现场须能操作实体急停。
最后一点到位后，依次返回倒数第二点直到第一点，再返回首次运动前记录的实际起点。
返程各段沿用对应去程段的参数；反向复用关节插补，不重现拖拽示教过程的手动轨迹。
返回起点后登出，不自动回零、下使能或断电；异常时停止序列，不自动返程。
"""
import argparse
import math
import re
import sys
import time
from datetime import datetime
from pathlib import Path


DEFAULT_FILE = Path(__file__).resolve().with_name("机械臂移动顺序：从外到内.txt")
NUMBER = r"[-+]?(?:\d+(?:\.\d*)?|\.\d+)(?:[eE][-+]?\d+)?"
JOINT_TOL_RAD = math.radians(0.1)

# 未上电时自动调用power_on()；已上电时不重复调用。
AUTO_POWER_ON = True
# 已上电但未使能时，自动调用enable_robot()，成功并确认状态后才发送运动。
AUTO_ENABLE = True
# enable_robot返回后等待状态更新的时间；不覆盖SDK调用自身的阻塞。
ENABLE_TIMEOUT_SECONDS = 15.0

# ===== 每段运动参数：运行前在这里修改 =====
# speed_deg：本段关节速度(°/s)，0 < 速度 <= 10；不是TCP平移或姿态旋转速度。
# dwell：到位后停留秒数，>=0；timeout：本段到位等待超时秒数，>0。
# 第1段为当前位置到第1点；后续每段为上一个点到当前点。
# 配置按目标文件从上到下逐项对应，点位数量变化时须同步修改。
# 返程参数按相反顺序复用：最后点->前一点使用第9行，第一点->实际起点使用第1行。
ACTION_SETTINGS = [
    {"speed_deg": 5.0, "dwell": 0, "timeout": 180.0},  # 1: 当前位置 -> 10:22:02
    {"speed_deg": 5.0, "dwell": 0, "timeout": 180.0},  # 2: 10:22:02 -> 10:21:07
    {"speed_deg": 5.0, "dwell": 0, "timeout": 180.0},  # 3: 10:21:07 -> 10:20:29
    {"speed_deg": 10.0, "dwell": 0, "timeout": 180.0},  # 4: 10:20:29 -> 10:18:16，J5约+203.422°
    {"speed_deg": 5.0, "dwell": 0, "timeout": 180.0},  # 5: 10:18:16 -> 10:16:56
    {"speed_deg": 5.0, "dwell": 0, "timeout": 180.0},  # 6: 10:16:56 -> 10:15:59
    {"speed_deg": 5.0, "dwell": 0, "timeout": 180.0},  # 7: 10:15:59 -> 10:12:27
    {"speed_deg": 5.0, "dwell": 0, "timeout": 180.0},  # 8: 10:12:27 -> 10:11:43
    {"speed_deg": 5.0, "dwell": 0, "timeout": 180.0},  # 9: 10:11:43 -> 10:10:20
]



def load_points(path):
    text = path.read_text(encoding="utf-8-sig")
    blocks = re.split(r"(?=^\[\d{4}-\d{2}-\d{2}T)", text, flags=re.M)
    points = []
    for block in blocks:
        if not block.strip():
            continue
        header = re.match(
            r"\[([^\]]+)\]\s*工具ID=(\d+)\s+用户坐标系ID=(\d+)", block)
        if not header:
            raise ValueError("无法解析点位头部：" + block[:80])
        values = []
        for labels in (("X", "Y", "Z", "Rx", "Ry", "Rz"),
                       tuple("J%d" % i for i in range(1, 7))):
            row = []
            for label in labels:
                matches = re.findall(r"(?<!\w)" + label + r"=(" + NUMBER + r")(?![\w.])", block)
                if len(matches) != 1:
                    raise ValueError("点位字段缺失或重复：" + label)
                row.append(float(matches[0]))
            if not all(math.isfinite(v) for v in row):
                raise ValueError("点位包含非有限数值")
            values.append(row)
        points.append({"time": datetime.fromisoformat(header[1]),
                       "tool": int(header[2]), "frame": int(header[3]),
                       "tcp": values[0],
                       "joints": [math.radians(v) for v in values[1]]})
    if not points:
        raise ValueError("文件中没有目标点")
    # 文件排列就是运动顺序；即使时间戳逆序或重复，也不调整点位顺序。
    if len({(p["tool"], p["frame"]) for p in points}) != 1:
        raise ValueError("点位使用了不同工具或用户坐标系，请先统一示教设置")
    return points


def checked(step, result):
    if not result or result[0] != 0:
        raise RuntimeError("%s失败，SDK返回：%r" % (step, result))
    return result


def data(robot, method):
    result = checked(method, getattr(robot, method)())
    if len(result) < 2:
        raise RuntimeError(method + " 未返回数据")
    return result[1]


def vector(value):
    if len(value) != 6 or not all(math.isfinite(v) for v in value):
        raise RuntimeError("控制器未返回有效六维数据")
    return list(value)


def check_context(robot, point, status):
    if status[9] != point["tool"]:
        raise RuntimeError("当前工具ID与示教文件不符，请核对工具定义")
    if status[8] != point["frame"]:
        raise RuntimeError("当前用户坐标系ID与示教文件不符")
    if status[6] != 0:
        raise RuntimeError("请先退出拖拽模式")
    # 完整状态不含伺服模式；有此接口时仍单独保留检查。
    if callable(getattr(robot, "is_in_servomove", None)) and data(robot, "is_in_servomove") != 0:
        raise RuntimeError("请先退出伺服运动模式")


def wait_target(robot, point, timeout, from_point, to_point):
    deadline = time.monotonic() + timeout
    stable = 0
    while time.monotonic() < deadline:
        status = read_status(robot)
        check_context(robot, point, status)
        if not (status[2] and status[3]):
            raise RuntimeError("运动期间上电或使能状态丢失，停止序列")
        actual = vector(status[19])
        # 不做2*pi取模，防止把不同圈数误认为同一目标。
        error = max(abs(a-b) for a, b in zip(actual, point["joints"]))
        stable = stable + 1 if status[1] == 1 and error <= JOINT_TOL_RAD else 0
        if stable >= 3:
            # 复用同一次状态中的TCP和关节反馈，不再另发位姿/关节查询。
            tcp = vector(status[18])
            xyz_error = math.sqrt(sum((a-b)**2 for a, b in zip(tcp[:3], point["tcp"][:3])))
            if xyz_error > 2.0:
                raise RuntimeError("TCP位置偏差超过2mm，请核对工具标定和点位数据")
            print("第%d点→第%d点 已到位 [%s]：最大关节误差 %.4f°，TCP位置误差 %.3f mm" %
                  (from_point, to_point, point["time"].isoformat(),
                   math.degrees(error), xyz_error), flush=True)
            return
        time.sleep(0.1)
    raise TimeoutError("点位运动超时，停止序列；不重发运动指令")


def validate_settings(points):
    if len(ACTION_SETTINGS) != len(points):
        raise ValueError("ACTION_SETTINGS的段数必须与目标点数量一致")
    for index, config in enumerate(ACTION_SETTINGS, 1):
        for key in ("speed_deg", "dwell", "timeout"):
            value = config[key]
            if isinstance(value, bool) or not isinstance(value, (int, float)) or not math.isfinite(value):
                raise ValueError("第%d段%s须为有限数值" % (index, key))
        if not 0 < config["speed_deg"] <= 10 or config["dwell"] < 0 or config["timeout"] <= 0:
            raise ValueError("第%d段：速度须在(0,10]°/s，停留须>=0，超时须>0" % index)


def read_status(robot):
    result = checked("读取机器人完整状态", robot.get_robot_status())
    if (len(result) != 2 or not isinstance(result[1], (tuple, list)) or
            len(result[1]) < 24):
        raise RuntimeError("get_robot_status()缺少文档规定的状态字段，取消执行")
    status = result[1]
    # 官方SDK的robotstatus顺序：0故障、2上电、3使能、5保护停止、6拖拽、
    # 7软限位、22连接状态、23急停。忽略后续与运动就绪无关的附加字段。
    if any(status[i] not in (0, 1) for i in (1, 2, 3, 5, 6, 7, 22, 23)):
        raise RuntimeError("get_robot_status()状态标志无效，取消执行")
    if status[22] != 1:
        raise RuntimeError("SDK状态连接异常，取消执行")
    if status[23] != 0:
        raise RuntimeError("机器人处于急停状态，请在现场检查并处理")
    if status[0] != 0:
        raise RuntimeError("机器人故障码=%r，取消执行" % (status[0],))
    if status[5] or status[6] or status[7]:
        raise RuntimeError("机器人处于保护停止、拖拽或软限位状态，取消执行")
    return status


def read_ready_state(robot):
    status = read_status(robot)
    return status[2], status[3]


def print_diagnostics(robot):
    """只读查询；一个接口失败时继续收集其他接口，不清故障或修改安全配置。"""
    print("\n===== SDK只读诊断 =====", flush=True)
    for method in ("get_sdk_version", "get_robot_state", "get_robot_status"):
        query = getattr(robot, method, None)
        if not callable(query):
            print(method + "：当前SDK不提供", flush=True)
            continue
        try:
            print("诊断：正在调用 " + method + "()……", flush=True)
            result = query()
            print("%s 原始返回：%r" % (method, result), flush=True)
            if (method == "get_robot_status" and result and result[0] == 0 and
                    len(result) > 1 and isinstance(result[1], (list, tuple)) and len(result[1]) >= 10):
                names = ("故障码errcode", "到位inpos", "上电powered_on", "使能enabled",
                         "运行倍率rapidrate", "保护停止protective_stop", "拖拽drag_status",
                         "软限位on_soft_limit", "用户坐标系ID", "工具ID")
                print("按官方文档解释状态前10项：", flush=True)
                for name, value in zip(names, result[1]):
                    print("  %s = %r" % (name, value), flush=True)
        except Exception as exc:
            print("%s 查询失败：%s" % (method, exc), flush=True)
    print("===== 诊断结束 =====\n", flush=True)


def prepare_robot(robot):
    powered, enabled = read_ready_state(robot)
    if not powered:
        if not AUTO_POWER_ON:
            raise RuntimeError("机器人未上电，请先在示教器上完成上电，再运行；自动上电已关闭")
        result = robot.power_on()
        checked("上电", result)
        # 仅发送一次上电指令，允许状态反馈延迟；此等待不覆盖SDK调用自身的阻塞。
        deadline = time.monotonic() + 15.0
        while True:
            powered, enabled = read_ready_state(robot)
            if powered:
                break
            if time.monotonic() >= deadline:
                raise TimeoutError("power_on()返回成功，但15秒内未确认上电，请查看下方SDK诊断")
            time.sleep(0.2)
    if not enabled:
        if not AUTO_ENABLE:
            raise RuntimeError("机器人未使能，自动使能已关闭，请先在示教器上使能")
        result = robot.enable_robot()
        checked("使能", result)
        # 返回码成功后仍检查实际状态；等待状态反馈更新，不重复发送使能指令。
        deadline = time.monotonic() + ENABLE_TIMEOUT_SECONDS
        while True:
            powered, enabled = read_ready_state(robot)
            if not powered:
                raise RuntimeError("使能过程中机器人掉电，取消执行")
            if enabled:
                break
            if time.monotonic() >= deadline:
                raise TimeoutError("enable_robot()返回成功，但%g秒内未确认使能，请查看下方SDK诊断" %
                                   ENABLE_TIMEOUT_SECONDS)
            time.sleep(0.1)
    if not (powered and enabled):
        raise RuntimeError("机器人未确认上电和使能，取消执行")


def run(robot, points):
    validate_settings(points)  # 全部配置在登录及发送运动之前校验。
    logged_in = False
    moving = False
    try:
        checked("登录", robot.login())
        logged_in = True
        status = read_status(robot)
        check_context(robot, points[0], status)
        if status[1] != 1:
            raise RuntimeError("机器人尚未停止，取消执行")
        if not callable(getattr(robot, "is_in_servomove", None)):
            disable_servo = getattr(robot, "servo_move_enable", None)
            if not callable(disable_servo):
                raise RuntimeError("当前SDK既不能查询也不能退出伺服模式，请使用配套SDK")
            checked("退出伺服运动模式", disable_servo(False))
        try:
            prepare_robot(robot)
        except Exception:
            print_diagnostics(robot)
            raise
        status = read_status(robot)
        check_context(robot, points[0], status)
        if status[1] != 1:
            raise RuntimeError("记录起点前机器人未停止")
        start_point = {
            "time": datetime.now().astimezone(),
            "tool": points[0]["tool"], "frame": points[0]["frame"],
            "joints": vector(status[19]),
            "tcp": vector(status[18]),
        }
        # 不重复最后一点；反向经过全部中间点，最后补上本次运动的实际起点。
        route = points + list(reversed(points[:-1])) + [start_point]
        settings = ACTION_SETTINGS + list(reversed(ACTION_SETTINGS))
        # 文件点位编号1～N；实际起点编号0，去程和返程使用同一套编号。
        point_numbers = list(range(1, len(points)+1)) + list(range(len(points)-1, -1, -1))
        from_point = 0
        for point, config, to_point in zip(route, settings, point_numbers):
            speed_deg, dwell, timeout = config["speed_deg"], config["dwell"], config["timeout"]
            # 停留后重新获取一次完整状态，保留运动前全部检查。
            # 无需为打印变化量再次读取关节角；到位关节反馈已包含在上一段状态中。
            status = read_status(robot)
            check_context(robot, point, status)
            if status[1] != 1:
                raise RuntimeError("发送下一点前机器人未停止")
            if not (status[2] and status[3]):
                raise RuntimeError("运动前上电或使能状态丢失，取消后续运动")
            # 非阻塞发送以便轮询、超时和响应Ctrl+C；每次只发送一个目标。
            moving = True  # 应答失败也可能已经受理，因此仍尝试停止。
            checked("绝对关节运动", robot.joint_move(
                point["joints"], 0, False, math.radians(speed_deg)))
            wait_target(robot, point, timeout, from_point, to_point)
            moving = False
            from_point = to_point
            time.sleep(dwell)
        print("去程及返程执行完成，机械臂已回到首次运动前记录的实际起点。", flush=True)
    finally:
        if moving:
            try:
                checked("中止运动", robot.motion_abort())
                print("已发送中止运动指令，请核对现场停稳。", flush=True)
            except Exception as exc:
                print("中止运动失败，请现场处理：%s" % exc, file=sys.stderr)
        if logged_in:
            try:
                checked("登出", robot.logout())
            except Exception as exc:
                print("登出失败：%s" % exc, file=sys.stderr)


def main():
    parser = argparse.ArgumentParser(description=__doc__,
                                     formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("--file", type=Path, default=DEFAULT_FILE)
    parser.add_argument("--ip", required=True)
    mode = parser.add_mutually_exclusive_group()
    mode.add_argument("--execute", action="store_true", help="连接实机并执行；默认仅预览")
    mode.add_argument("--diagnose", action="store_true", help="只读SDK诊断，不上电、不使能、不移动")
    mode.add_argument("--enable-only", action="store_true", help="仅自动上电/使能并诊断，不发送运动指令")
    args = parser.parse_args()
    if args.diagnose or args.enable_only:
        import jkrc
        robot = jkrc.RC(args.ip)
        logged_in = False
        try:
            checked("登录", robot.login())
            logged_in = True
            if args.enable_only:
                try:
                    prepare_robot(robot)
                    print("上电/使能状态检查通过，未发送运动指令。", flush=True)
                finally:
                    print_diagnostics(robot)
            else:
                print_diagnostics(robot)
        finally:
            if logged_in:
                checked("登出", robot.logout())
        return
    points = load_points(args.file)
    validate_settings(points)
    if not args.execute:
        print("文件：%s；共%d点；使用ACTION_SETTINGS中的逐段参数" % (args.file, len(points)))
        for index, point in enumerate(points, 1):
            print("%d. %s 工具%d/坐标系%d TCP=%s" %
                  (index, point["time"].isoformat(), point["tool"], point["frame"], point["tcp"]))
            config = ACTION_SETTINGS[index-1]
            print("   速度 %g°/s，停留 %gs，超时 %gs" %
                  (config["speed_deg"], config["dwell"], config["timeout"]))
            if index > 1:
                delta = [math.degrees(b-a) for a, b in zip(points[index-2]["joints"], point["joints"])]
                print("   关节变化(°)：", [round(v, 3) for v in delta])
        print("返程：第%d点 → %s → 实际起点（执行时读取）；参数按去程相反顺序复用。" %
              (len(points), " → ".join("第%d点" % i for i in range(len(points)-1, 0, -1))))
        print("预览完成，未加载SDK、未连接机械臂。实机执行请加 --execute。")
        return
    import jkrc  # SDK二进制须与Python版本及位数匹配，和本文件放在同一目录。
    run(jkrc.RC(args.ip), points)


if __name__ == "__main__":
    try:
        main()
    except KeyboardInterrupt:
        print("收到退出指令，序列已退出。", file=sys.stderr)
        sys.exit(130)
    except Exception as exc:
        print("执行终止：%s" % exc, file=sys.stderr)
        sys.exit(1)
