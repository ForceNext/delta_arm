#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
读取三台驱动器的 PID 参数（**只读**，不写寄存器、不改变驱动器状态、不会让电机动作）。

驱动器：正点原子 PDxxS1 闭环步进（Modbus RTU，功能码 04H 读输入寄存器）
寄存器（见 tools/docs/ 手册 5.3.6~5.3.8）：

  0x25  电流环 PID   8 个寄存器 = 16 字节，4 个 float（大端）
        Q 轴 P / Q 轴 I / D 轴 P / D 轴 I
  0x26  速度环 PID   6 个寄存器 = 12 字节，3 个 uint32（大端）P / I / D
  0x27  位置环 PID   6 个寄存器 = 12 字节，3 个 uint32（大端）P / I / D

对应的请求/应答帧（以 1 号为例）：
  01 04 00 25 00 08 E0 07   →  01 04 10 <16 字节数据> CRC
  01 04 00 26 00 06 91 C3   →  01 04 0C <12 字节数据> CRC
  01 04 00 27 00 06 C0 03   →  01 04 0C <12 字节数据> CRC

用法：
  python3 read_pid.py                     # 三台 × 三个环，表格输出
  python3 read_pid.py --axis 1            # 只看 1 号
  python3 read_pid.py --axis 1,3          # 只看 1、3 号
  python3 read_pid.py --loop position     # 只看位置环（current / speed / position）
  python3 read_pid.py --json              # 机器可读输出（便于脚本处理）
  python3 read_pid.py --raw               # 表格里附带原始应答帧（排障用）
  python3 read_pid.py --dev /dev/ttyACM1 --baud 256000
  python3 read_pid.py --trials 20 --window 0.2   # 链路较差时加重试、放长接收窗口

注意：
  * 运行前先停掉 delta_bottom —— 一根 RS485 只能有一个主站；
  * 这三台驱动器偶发坏帧，脚本做 CRC 校验 + 重试（--trials / --until-ok），失败会打印原始帧；
  * 0x25/0x26/0x27 的应答较长（21/17 字节），对 256000 的时序/波特率误差更敏感，
    实测偶发“帧中间错位”（CRC 失败）。进一步实测：0x2A 短帧需要 ≥0.5s 事务间隔，
    0x25/0x26 长帧需要 2~5s 间隔才稳定；脚本默认 --gap 0.5，失败按 2 倍退避到 5s，
    必要时用 --until-ok --max-wait 60；失败项默认还会隔 5s 补读一轮（--passes）。也可以把总线降到 115200（驱动器 0x67），
    或检查共地/120Ω 终端电阻/双绞屏蔽；
  * 波特率 256000 是非标准值，用 termios2 + BOTHER 设置（与底层 C++ 一致）。
"""

import argparse
import json
import os
import select
import struct
import sys
import termios
import time

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
import probe_bus as pb          # noqa: E402  建帧 / CRC / 任意波特率
import set_angle as sa          # noqa: E402  共享内存（判断底层是否在跑）

DEV = "/dev/ttyACM0"
BAUD = 256000

# (key, 中文名, 寄存器地址, 寄存器数, 解码格式, 字段名)
#   0x25 = 8 个寄存器 = 16 字节 = 4 个 float（大端）
#   0x26 / 0x27 = 6 个寄存器 = 12 字节 = 3 个 uint32（大端）
LOOPS = [
    ("current",  "电流环", 0x25, 8, ">4f", ("Q_P", "Q_I", "D_P", "D_I")),
    ("speed",    "速度环", 0x26, 6, ">3I", ("P", "I", "D")),
    ("position", "位置环", 0x27, 6, ">3I", ("P", "I", "D")),
]


def bottom_alive():
    """底层在跑吗（看共享内存 status.seq 是否在变化）——在跑就别抢串口"""
    try:
        semid = sa.sem_open(sa.SEM_KEY)
        mm = sa.shm_map()
        data = sa.ArmSharedData.from_buffer(mm)
        sa.sem_p(semid)
        a = data.status.seq
        sa.sem_v(semid)
        time.sleep(0.15)
        sa.sem_p(semid)
        b = data.status.seq
        sa.sem_v(semid)
        return b != a
    except Exception:
        return False


def open_port(dev, baud):
    """打开串口：原始模式 + 8N1 + 任意波特率，返回 fd"""
    fd = os.open(dev, os.O_RDWR | os.O_NOCTTY | os.O_NONBLOCK)
    a = termios.tcgetattr(fd)
    iflag, oflag, cflag, lflag, isp, osp, cc = a
    cflag = (cflag & ~termios.CSIZE) | termios.CS8
    cflag &= ~(termios.PARENB | termios.CSTOPB | termios.CRTSCTS)
    cflag |= termios.CREAD | termios.CLOCAL
    lflag &= ~(termios.ICANON | termios.ECHO | termios.ECHOE |
               termios.ECHONL | termios.ISIG)
    iflag &= ~(termios.IXON | termios.IXOFF | termios.IXANY | termios.IGNBRK |
               termios.BRKINT | termios.PARMRK | termios.ISTRIP | termios.INLCR |
               termios.IGNCR | termios.ICRNL)
    oflag &= ~(termios.OPOST | termios.ONLCR)
    cc[termios.VMIN] = 0
    cc[termios.VTIME] = 0
    termios.tcsetattr(fd, termios.TCSANOW,
                      [iflag, oflag, cflag, lflag, termios.B9600, termios.B9600, cc])
    real_is, real_os = pb.set_baud(fd, baud)
    if real_is != baud or real_os != baud:
        print(f"[警告] 波特率 {baud} 未生效（回读 ispeed={real_is} ospeed={real_os}）",
              file=sys.stderr)
    return fd


def drain(fd, quiet_s=0.003, max_s=0.03):
    """读掉总线上残留的字节，直到静默 quiet_s。

    与底层 C++ ModbusMaster 的 idle_gap/need_drain 同一思路：上一帧的迟到尾巴
    若留在接收缓冲里，会被下一次事务当成自己的应答，造成连锁坏帧。
    """
    t0 = time.monotonic()
    while time.monotonic() - t0 < max_s:
        r, _, _ = select.select([fd], [], [], quiet_s)
        if not r:
            return
        if not os.read(fd, 4096):
            return


def recv_frame(fd, window_s, exp_len):
    """按窗口收一帧：收到 exp_len 字节或窗口超时为止。

    不用「首字节 20ms + 帧内每字节 12ms」的严格收帧：实测 0x25/0x26 这类长应答
    在驱动器内部可能有超过 12ms 的停顿，严格模式会截断或错位；整体收帧更稳。
    """
    buf = b""
    t0 = time.monotonic()
    while time.monotonic() - t0 < window_s:
        r, _, _ = select.select([fd], [], [], 0.005)
        if r:
            d = os.read(fd, 4096)
            if d:
                buf += d
                if len(buf) >= exp_len:
                    break
    return buf


def try_parse(raw, addr, count):
    """在接收缓冲里找一帧有效应答（允许前面混入杂字节）。

    返回 (data, frame, err)：
      data  —— 数据区字节（成功时非 None）
      frame —— 有效帧本身（成功）或原始缓冲（失败）
      err   —— 失败原因（成功为 None）

    为什么要在整个缓冲里找：偶发坏帧时，上一帧的尾巴或一个杂字节可能排在前面；
    从 offset 0 死解析会直接判失败，从任意 offset 找有效帧更稳。
    """
    if len(raw) < 5:
        return None, raw, f"无应答或帧太短（{len(raw)} 字节）"

    exp_data = count * 2
    first_err = None
    for off in range(0, len(raw) - 4):
        if raw[off] != addr:
            continue
        func = raw[off + 1]
        # 异常应答 5 字节：addr 84 code crc2
        if func == 0x84:
            if (off + 5 <= len(raw) and
                    pb.crc16(raw[off:off + 3]) == raw[off + 3] | (raw[off + 4] << 8)):
                return None, raw[off:off + 5], f"从站异常码 0x{raw[off + 2]:02X}"
            continue
        if func != 0x04:
            continue
        n = raw[off + 2]
        if n != exp_data:
            if first_err is None:
                first_err = f"字节数不符（期望 {exp_data}，收到 {n}）"
            continue
        end = off + 3 + n + 2
        if end > len(raw):
            if first_err is None:
                first_err = f"帧不完整（{len(raw)} 字节）"
            continue
        crc_rx = raw[off + 3 + n] | (raw[off + 4 + n] << 8)
        if pb.crc16(raw[off:off + 3 + n]) != crc_rx:
            if first_err is None:
                first_err = (
                    f"CRC 错（收到 {crc_rx:04X}，"
                    f"计算 {pb.crc16(raw[off:off + 3 + n]):04X}）")
            continue
        return raw[off + 3:off + 3 + n], raw[off:end], None

    if first_err is not None:
        return None, raw, first_err
    return None, raw, f"地址不匹配（期望 {addr}，收到 {raw[0]:02X}）"


def read_regs(fd, addr, start, count, trials, window_s,
              retry_gap_s=0.05, max_wait_s=0.0):
    """读 count 个输入寄存器（04H）。

    返回 (data, raw, err, attempts)：
      data  —— 数据区字节（不含 addr/func/字节数/CRC），成功时非 None
      raw   —— 最后一帧原始字节（排障用）
      err   —— 失败原因，成功为 None
      attempts —— 实际尝试次数

    重试策略：
      * max_wait_s <= 0：最多 trials 次；
      * max_wait_s > 0：一直重试直到成功或超过 max_wait_s（--until-ok）。
    长应答（0x25/0x26/0x27）在总线上更容易出现中间错位，重试/等待比一次判死更实际。
    """
    req = pb.build_read(addr, start, count)
    exp_len = 5 + count * 2                 # addr + func + 字节数 + 数据 + CRC2
    last_raw, last_err = b"", "无应答"
    t_start = time.monotonic()
    attempts = 0
    gap = max(retry_gap_s, 0.2)      # 失败后从 0.2s 起，按 2 倍退避，封顶 5s
    while True:
        attempts += 1
        termios.tcflush(fd, termios.TCIFLUSH)
        drain(fd)
        os.write(fd, req)
        try:
            termios.tcdrain(fd)
        except Exception:
            pass
        raw = recv_frame(fd, window_s, exp_len)
        drain(fd)               # 把本帧之后残留的字节清掉，别留给下一条

        data, frame, err = try_parse(raw, addr, count)
        if data is not None:
            time.sleep(0.002)   # 帧间留 2ms 静默
            return data, frame, None, attempts

        last_raw, last_err = raw, err
        if max_wait_s > 0.0:
            if time.monotonic() - t_start >= max_wait_s:
                return None, last_raw, last_err, attempts
        elif attempts >= trials:
            return None, last_raw, last_err, attempts
        time.sleep(gap)
        gap = min(gap * 2.0, 5.0)


def fmt(value, is_int):
    # float 是驱动器里的 float32，7 位有效数字足够；.9g 会把 0.001 打成 0.00100000005
    return str(int(value)) if is_int else f"{value:.7g}"


def main():
    ap = argparse.ArgumentParser(description="读取 PDxxS1 三台驱动器的 PID 参数（只读）")
    ap.add_argument("--axis", default="1-3", help="轴/从站地址，如 1、1,3、1-3（默认 1-3）")
    ap.add_argument("--loop", nargs="+", choices=[k for k, *_ in LOOPS],
                    help="只读某几个环：current / speed / position（默认全部）")
    ap.add_argument("--trials", type=int, default=12,
                    help="每项重试次数（默认 12；--until-ok 时忽略）")
    ap.add_argument("--window", type=float, default=0.12,
                    help="整帧接收窗口（秒，默认 0.12；0x25 这类长应答可加大到 0.2）")
    ap.add_argument("--gap", type=float, default=0.5,
                    help="项间/重试起始间隔（秒，默认 0.5；实测 0x25/0x26 长帧需要 2~5s，失败会自动加倍退避到 5s）")
    ap.add_argument("--until-ok", action="store_true",
                    help="失败时持续重试，直到成功或 --max-wait 用完（适总线偶发坏帧）")
    ap.add_argument("--max-wait", type=float, default=30.0,
                    help="配合 --until-ok：每个环最多等多少秒（默认 30）")
    ap.add_argument("--passes", type=int, default=3,
                    help="失败项的补读轮数（默认 3；每轮之间等 --pass-gap）")
    ap.add_argument("--pass-gap", type=float, default=5.0,
                    help="补读轮之间的等待（秒，默认 5）")
    ap.add_argument("--dev", default=None, help="串口设备，默认 /dev/ttyACM0")
    ap.add_argument("--baud", type=int, default=BAUD, help="波特率（默认 256000）")
    ap.add_argument("--json", action="store_true", help="以 JSON 输出（不打印表格）")
    ap.add_argument("--raw", action="store_true", help="表格里附带原始应答帧")
    args = ap.parse_args()

    try:
        axes = sorted(set(pb.parse_addrs(args.axis)))
        assert axes and all(1 <= a <= 255 for a in axes)
    except Exception:
        print("--axis 格式不对，示例：--axis 1-3 或 --axis 1,3", file=sys.stderr)
        return 1

    loops = [lp for lp in LOOPS if not args.loop or lp[0] in args.loop]
    dev = args.dev or DEV

    if not os.path.exists(dev):
        print(f"[错误] 串口不存在: {dev}", file=sys.stderr)
        return 1

    if bottom_alive():
        print("[拒绝] delta_bottom 正在运行（共享内存 status.seq 在变化），串口被它占用。\n"
              "       请先停掉底层再读 PID（一根 RS485 只能有一个主站）。", file=sys.stderr)
        return 1

    try:
        fd = open_port(dev, args.baud)
    except PermissionError:
        print(f"[错误] 没有权限打开 {dev}：把当前用户加入 dialout 组，或临时用 sudo 运行。",
              file=sys.stderr)
        return 1
    except OSError as e:
        print(f"[错误] 打开 {dev} 失败: {e}", file=sys.stderr)
        return 1

    source = f"直连串口 {dev} @ {args.baud}"
    if not args.json:
        print(f"数据来源：{source}")
        print("寄存器  ：0x25 电流环 / 0x26 速度环 / 0x27 位置环（手册 5.3.6~5.3.8）")
        print()

    out = {"source": source, "axes": []}
    ok_cnt = total_cnt = 0

    try:
        for addr in axes:
            axis_item = {"axis": addr, "addr": addr, "ok": True, "loops": {}}
            if not args.json:
                print(f"轴 {addr}（addr={addr}）")
            for key, label, reg, count, fmt_str, fields in loops:
                total_cnt += 1
                data, raw, err, attempts = read_regs(
                    fd, addr, reg, count, args.trials, args.window,
                    retry_gap_s=args.gap,
                    max_wait_s=(args.max_wait if args.until_ok else 0.0))
                raw_hex = raw.hex(" ").upper() if raw else ""
                if data is not None:
                    ok_cnt += 1
                    vals = struct.unpack(fmt_str, data)
                    is_int = fmt_str.endswith("I")
                    values = {name: (int(v) if is_int else float(v))
                              for name, v in zip(fields, vals)}
                    loop_item = {"ok": True, "reg": f"0x{reg:02X}",
                                 "values": values, "raw": raw_hex,
                                 "error": None, "attempts": attempts}
                    if not args.json:
                        shown = "  ".join(f"{name}={fmt(v, is_int)}"
                                          for name, v in zip(fields, vals))
                        retry = f"（重试 {attempts} 次）" if attempts > 1 else ""
                        print(f"  {label}(0x{reg:02X})  {shown}{retry}"
                              + (f"    [{raw_hex}]" if args.raw else ""))
                else:
                    axis_item["ok"] = False
                    loop_item = {"ok": False, "reg": f"0x{reg:02X}",
                                 "values": None, "raw": raw_hex,
                                 "error": err, "attempts": attempts}
                    if not args.json:
                        print(f"  {label}(0x{reg:02X})  读取失败（{attempts} 次）：{err}"
                              + (f"    [{raw_hex}]" if raw_hex else ""))
                axis_item["loops"][key] = loop_item
                time.sleep(args.gap)
            out["axes"].append(axis_item)
            if not args.json:
                print()

        # 失败项补读：坏帧是阵发性的，隔几秒再来一轮往往能过
        if ok_cnt < total_cnt and args.passes > 1:
            for p in range(1, args.passes):
                if ok_cnt == total_cnt:
                    break
                if not args.json:
                    print(f"\n--- 第 {p + 1} 轮补读失败项（先等 {args.pass_gap:.1f}s）---")
                time.sleep(args.pass_gap)
                for axis_item in out["axes"]:
                    addr = axis_item["addr"]
                    for key, label, reg, count, fmt_str, fields in loops:
                        item = axis_item["loops"].get(key)
                        if item is None or item["ok"]:
                            continue
                        data, raw, err, attempts = read_regs(
                            fd, addr, reg, count, args.trials, args.window,
                            retry_gap_s=args.gap,
                            max_wait_s=(args.max_wait if args.until_ok else 0.0))
                        raw_hex = raw.hex(" ").upper() if raw else ""
                        if data is not None:
                            ok_cnt += 1
                            vals = struct.unpack(fmt_str, data)
                            is_int = fmt_str.endswith("I")
                            values = {name: (int(v) if is_int else float(v))
                                      for name, v in zip(fields, vals)}
                            item.update({"ok": True, "values": values,
                                         "raw": raw_hex, "error": None,
                                         "attempts": attempts})
                            if not args.json:
                                shown = "  ".join(f"{name}={fmt(v, is_int)}"
                                                  for name, v in zip(fields, vals))
                                print(f"  [补读成功] 轴{addr} {label}(0x{reg:02X})  "
                                      f"{shown}（{attempts} 次）")
                        else:
                            item.update({"values": None, "raw": raw_hex,
                                         "error": err, "attempts": attempts})
                            if not args.json:
                                print(f"  [补读失败] 轴{addr} {label}(0x{reg:02X})  "
                                      f"{err}（{attempts} 次）")
                        axis_item["ok"] = all(li["ok"] for li in axis_item["loops"].values())
                        time.sleep(args.gap)
    finally:
        os.close(fd)

    if args.json:
        print(json.dumps(out, ensure_ascii=False, indent=2))
        return 0 if ok_cnt == total_cnt else 1

    bad = total_cnt - ok_cnt
    if bad:
        print(f"[结果] {ok_cnt}/{total_cnt} 项读取成功，{bad} 项失败"
              f"（可加 --until-ok --max-wait 60 持续重试；或检查共地/终端电阻/双绞屏蔽）", file=sys.stderr)
        return 1
    print(f"[结果] {ok_cnt}/{total_cnt} 项全部读取成功")
    return 0


if __name__ == "__main__":
    sys.exit(main())
