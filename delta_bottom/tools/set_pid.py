#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
设置位置环 / 速度环 PID（会改驱动器参数；不带 --save 时掉电恢复旧值）。

寄存器（手册 5.3.22 / 5.3.35 / 5.2.4）：
  位置环 PID  10H 写 6 个寄存器 @0x63：P / I / D 各 uint32（大端）
  速度环 PID  10H 写 6 个寄存器 @0x73：P / I / D 各 uint32（大端）
  参数保存    06H 写 0x0004 = 0x0001（保存所有掉电不丢失的参数）
  读回校验    04H 读 0x27（位置环）/ 0x26（速度环），各 6 个寄存器

用法：
  python3 set_pid.py --show                          # 只看当前值
  python3 set_pid.py --axis 1 --loop position 900 30 320
  python3 set_pid.py --axis 1,2,3 --loop position 900 30 320 --save
  python3 set_pid.py --axis 1 --loop speed 8 35 20 --dry-run
  python3 set_pid.py --save-only --axis 1            # 只保存当前 RAM 值
  python3 set_pid.py --restore tools/.pid_backup_20261203-100000.json --save

安全说明：
  * 运行前先停掉 delta_bottom —— 一根 RS485 只能有一个主站；
  * 改 PID 立即生效，可能引起抖动/啸叫/动作。先支撑机械臂、清空工作空间，
    小步改（例如 P 每次 10~20%），验证后再 --save；
  * 不带 --save 时只写驱动器 RAM，掉电/重启会恢复上次保存的值，适合试调；
  * 电流环 0x25 手册只有读命令，本脚本不写电流环；
  * 总线偶发坏帧：写命令 21 字节，失败会重试；写后一定用 0x27/0x26 读回校验，
    读回不一致不会保存。
"""

import argparse
import json
import os
import struct
import sys
import termios
import time

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
import motor_ports as mp
import probe_bus as pb          # noqa: E402  建帧 / CRC / 波特率
import read_pid as rp           # noqa: E402  收帧 / 重试 / 读 PID

# 写入寄存器 / 读回寄存器（注意写和读的地址不同）
WRITE_REG = {"position": 0x63, "speed": 0x73}
READ_REG = {"position": 0x27, "speed": 0x26}
FIELDS = ("P", "I", "D")
SAVE_REG = 0x0004


def build_set_pid(addr, reg, p, i, d):
    """10H 写 6 个寄存器：P/I/D 各 uint32 大端。"""
    body = bytes([addr, 0x10, 0x00, reg, 0x00, 0x06, 0x0C])
    body += struct.pack(">III", p, i, d)
    c = pb.crc16(body)
    return body + bytes([c & 0xFF, c >> 8])


def build_save(addr):
    """06H 写 0x0004 = 1：保存参数。"""
    body = bytes([addr, 0x06, 0x00, SAVE_REG, 0x00, 0x01])
    c = pb.crc16(body)
    return body + bytes([c & 0xFF, c >> 8])


def send_expect_ack(fd, frame, addr, func, reg, val, window=0.2, gap=2.0, trials=10):
    """发送一帧并等 8 字节 ACK（10H / 06H 的回显），失败重试。

    返回 (ok, raw, err, attempts)。写操作是幂等的，重试安全。
    """
    last_raw, last_err = b"", "无应答"
    gap = max(gap, 0.2)
    for attempt in range(1, trials + 1):
        termios.tcflush(fd, termios.TCIFLUSH)
        rp.drain(fd)
        os.write(fd, frame)
        try:
            termios.tcdrain(fd)
        except Exception:
            pass
        raw = rp.recv_frame(fd, window, 8)
        rp.drain(fd)

        ok = (len(raw) >= 8 and raw[0] == addr and raw[1] == func
              and raw[2] == 0x00 and raw[3] == reg
              and raw[4] == 0x00 and raw[5] == val
              and pb.crc16(raw[:6]) == raw[6] | (raw[7] << 8))
        if ok:
            return True, raw, None, attempt

        last_raw = raw
        if len(raw) < 8:
            last_err = f"无应答或 ACK 太短（{len(raw)} 字节）"
        elif raw[0] != addr or raw[1] != func:
            last_err = f"ACK 不匹配（{raw[0]:02X} {raw[1]:02X}）"
        elif pb.crc16(raw[:6]) != (raw[6] | (raw[7] << 8)):
            last_err = (f"ACK CRC 错（收到 {raw[6] | (raw[7] << 8):04X}，"
                        f"计算 {pb.crc16(raw[:6]):04X}）")
        else:
            last_err = "ACK 寄存器/数量不匹配"
        time.sleep(gap)
        gap = min(gap * 2.0, 5.0)
    return False, last_raw, last_err, trials


def read_pid_vals(fd, addr, loop, window, verify_wait, gap):
    """读回 P/I/D，返回 (values, raw, err, attempts)。"""
    reg = READ_REG[loop]
    data, raw, err, attempts = rp.read_regs(
        fd, addr, reg, 6, 1, window,
        retry_gap_s=gap, max_wait_s=verify_wait)
    if data is None:
        return None, raw, err, attempts
    p, i, d = struct.unpack(">3I", data)
    return {"P": p, "I": i, "D": d}, raw, None, attempts


def fmt_pid(v):
    return f"{v['P']} / {v['I']} / {v['D']}"


def backup_path(loop):
    stamp = time.strftime("%Y%m%d-%H%M%S")
    return os.path.join(HERE, f".pid_backup_{loop}_{stamp}.json")


def write_backup(loop, values):
    path = backup_path(loop)
    with open(path, "w", encoding="utf-8") as f:
        json.dump({
            "time": time.strftime("%Y-%m-%d %H:%M:%S"),
            "loop": loop,
            "values": {str(k): v for k, v in values.items()},
        }, f, ensure_ascii=False, indent=2)
    return path


def main():
    ap = argparse.ArgumentParser(description="设置 PDxxS1 位置环/速度环 PID（写参数，谨慎操作）")
    ap.add_argument("values", nargs="*", type=int, help="P I D（三个整数）")
    ap.add_argument("--axis", default="1-3", help="轴/从站地址，如 1、1,3、1-3（默认 1-3）")
    ap.add_argument("--loop", choices=("position", "speed"), default="position",
                    help="position=位置环 0x63/读 0x27；speed=速度环 0x73/读 0x26")
    ap.add_argument("--show", action="store_true", help="只读当前 PID，不写")
    ap.add_argument("--dry-run", action="store_true", help="只打印将发送的帧，不写入")
    ap.add_argument("--save", action="store_true",
                    help="写入并校验成功后，发 0x04=1 保存到掉电不丢失参数")
    ap.add_argument("--save-only", action="store_true", help="只发保存命令，不改 PID")
    ap.add_argument("--restore", metavar="FILE", help="从备份 JSON 恢复 PID")
    ap.add_argument("--no-backup", action="store_true", help="不写备份文件")
    ap.add_argument("--force", action="store_true", help="读不到旧值时仍继续（没有备份）")
    ap.add_argument("--gap", type=float, default=2.0,
                    help="事务间隔起始值（秒，默认 2.0；失败自动加倍退避到 5s）")
    ap.add_argument("--window", type=float, default=0.2, help="等应答窗口（秒，默认 0.2）")
    ap.add_argument("--verify-wait", type=float, default=15.0,
                    help="写后读回校验最多等多少秒（默认 15）")
    ap.add_argument("--write-trials", type=int, default=5,
                    help="写入尝试次数（默认 5；每次写后都读回校验）")
    ap.add_argument("--settle", type=float, default=2.0,
                    help="读旧值后、首次写入前等待（秒，默认 2）")
    ap.add_argument("--dev", default=None, help="指定共用串口，默认各轴使用 ACM0/1/2")
    ap.add_argument("--baud", type=int, default=rp.BAUD, help="波特率（默认 256000）")
    ap.add_argument("--raw", action="store_true", help="打印写/ACK 原始帧")
    args = ap.parse_args()

    try:
        axes = sorted(set(pb.parse_addrs(args.axis)))
        assert axes and all(1 <= a <= 255 for a in axes)
    except Exception:
        print("--axis 格式不对，示例：--axis 1-3 或 --axis 1,3", file=sys.stderr)
        return 1

    try:
        dev = mp.devices(axes, args.dev)
    except ValueError as e:
        print(e, file=sys.stderr)
        return 1
    if rp.bottom_alive():
        print("[拒绝] delta_bottom 正在运行（共享内存 status.seq 在变化），串口被它占用。\n"
              "       请先停掉底层再改 PID（一根 RS485 只能有一个主站）。", file=sys.stderr)
        return 1

    # —— 仅保存 ——
    if args.save_only:
        try:
            fds = mp.open_axes(dev, args.baud)
        except OSError as e:
            print(f"[错误] 打开 {dev} 失败: {e}", file=sys.stderr)
            return 1
        bad = 0
        try:
            for addr in axes:
                frame = build_save(addr)
                ok, raw, err, att = send_expect_ack(
                    fds[addr], frame, addr, 0x06, SAVE_REG, 0x01,
                    window=args.window, gap=args.gap)
                print(f"轴{addr} 保存: {'OK' if ok else '失败'}（{att} 次）"
                      + (f"  [{raw.hex(' ').upper()}]" if args.raw else ""))
                bad += not ok
        finally:
            mp.close_axes(fds)
        return 0 if bad == 0 else 1

    # —— 恢复模式：从备份读 loop/values ——
    restore_loop = None
    restore_values = None
    if args.restore:
        try:
            j = json.load(open(args.restore, encoding="utf-8"))
            restore_loop = j["loop"]
            restore_values = {
                int(k): {f: int(v[f]) for f in FIELDS}
                for k, v in j["values"].items()
            }
            assert restore_loop in WRITE_REG
        except Exception as e:
            print(f"[错误] 读取备份失败: {e}", file=sys.stderr)
            return 1
        loop = restore_loop
        if args.loop != "position" and args.loop != loop:
            print(f"[警告] 备份里是 {loop} 环，忽略 --loop {args.loop}", file=sys.stderr)
        if any(a not in restore_values for a in axes):
            print("[错误] 备份里没有这些轴的数据，检查 --axis", file=sys.stderr)
            return 1
    else:
        loop = args.loop
        if not args.show:
            if len(args.values) != 3:
                print("用法：set_pid.py --axis 1 --loop position P I D（三个整数）", file=sys.stderr)
                return 1
            if any(v < 0 or v > 0xFFFFFFFF for v in args.values):
                print("P/I/D 必须是 0~4294967295 的整数", file=sys.stderr)
                return 1
            target = dict(zip(FIELDS, args.values))
            if target["P"] == 0:
                print("[警告] P=0：位置环/速度环没有比例增益，可能完全没刚度", file=sys.stderr)

    try:
        fds = mp.open_axes(dev, args.baud)
    except PermissionError:
        print(f"[错误] 没有权限打开 {dev}：把当前用户加入 dialout 组，或临时用 sudo。",
              file=sys.stderr)
        return 1
    except OSError as e:
        print(f"[错误] 打开 {dev} 失败: {e}", file=sys.stderr)
        return 1

    try:
        # —— 只读模式 ——
        if args.show:
            print(f"数据来源：{dev} @ {args.baud}")
            print("  轴   环        P / I / D")
            bad = 0
            for addr in axes:
                vals, raw, err, att = read_pid_vals(
                    fds[addr], addr, loop, args.window, args.verify_wait, args.gap)
                if vals is None:
                    print(f"  {addr}   {loop:8s}  读取失败：{err}")
                    bad += 1
                else:
                    print(f"  {addr}   {loop:8s}   {fmt_pid(vals)}")
            return 0 if bad == 0 else 1

        # —— 目标值 ——
        want = restore_values if args.restore else {a: target for a in axes}

        if args.dry_run:
            for addr in axes:
                frame = build_set_pid(addr, WRITE_REG[loop], *[want[addr][k] for k in FIELDS])
                print(f"  [dry-run] 轴{addr} 将发送：{frame.hex(' ').upper()}")
            return 0

        # —— 读当前值（备份/回滚用；restore 时也先读当前值）——
        current = {}
        for addr in axes:
            vals, raw, err, att = read_pid_vals(
                fds[addr], addr, loop, args.window, args.verify_wait, args.gap)
            if vals is None:
                print(f"[警告] 轴{addr} 当前值读取失败：{err}", file=sys.stderr)
                if not args.force:
                    print("       没有当前值就无法备份/回滚；确认要继续请加 --force，"
                          "或先解决总线问题。", file=sys.stderr)
                    return 1
            else:
                current[addr] = vals

        if args.restore:
            print(f"从 {args.restore} 恢复 {loop} 环：")
            for addr in axes:
                print(f"  轴{addr}: {fmt_pid(want[addr])}"
                      + (f"（当前 {fmt_pid(current[addr])}）" if addr in current else ""))
        else:
            print(f"轴{axes}  {loop} 环："
                  f"{FIELDS[0]}/{FIELDS[1]}/{FIELDS[2]}  {fmt_pid(target)}")

        if not args.no_backup and current:
            path = write_backup(loop, current)
            print(f"当前值已备份：{path}")

        # 读旧值后等一会再写：总线上刚发生过事务，立即写容易撞上坏帧
        if args.settle > 0:
            print(f"等待 {args.settle:.1f}s 后开始写入...")
            time.sleep(args.settle)

        bad = 0
        for addr in axes:
            w = want[addr]
            gap = max(args.gap, 0.5)
            done = False
            for attempt in range(1, args.write_trials + 1):
                frame = build_set_pid(addr, WRITE_REG[loop], w["P"], w["I"], w["D"])
                # ACK 只作参考：8 字节 ACK 很容易在总线上被破坏，但 21 字节写帧可能已经成功。
                # 真正的判据是下面的读回值。
                ack_ok, ack_raw, ack_err, _ = send_expect_ack(
                    fds[addr], frame, addr, 0x10, WRITE_REG[loop], 0x06,
                    window=args.window, gap=0.0, trials=1)
                if args.raw:
                    print(f"  轴{addr} 第{attempt}次 写帧 {frame.hex(' ').upper()}  "
                          f"ACK {ack_raw.hex(' ').upper() if ack_raw else '无'}")
                # 写后等一会再读回：驱动器/总线都需要恢复时间
                time.sleep(max(1.0, args.gap))
                got, rraw, rerr, ratt = read_pid_vals(
                    fds[addr], addr, loop, args.window, args.verify_wait, args.gap)
                if got == w:
                    note = "ACK OK" if ack_ok else "ACK 坏但读回一致"
                    print(f"轴{addr} {loop} 环：{fmt_pid(w)}  写入+读回 OK"
                          f"（第{attempt}次，{note}）")
                    done = True
                    break
                if got is None:
                    print(f"  轴{addr} 第{attempt}次：写后读回失败：{rerr}",
                          file=sys.stderr)
                else:
                    print(f"  轴{addr} 第{attempt}次：读回 {fmt_pid(got)}，"
                          f"与目标 {fmt_pid(w)} 不符", file=sys.stderr)
                if attempt < args.write_trials:
                    time.sleep(gap)
                    gap = min(gap * 2.0, 5.0)
            if not done:
                print(f"轴{addr} 写入失败（{args.write_trials} 次，写后读回均不符）",
                      file=sys.stderr)
                bad += 1
            time.sleep(args.gap)

        if bad:
            print(f"\n[结果] {bad} 项失败；失败项不会保存。", file=sys.stderr)
            return 1

        if args.save:
            print()
            for addr in axes:
                frame = build_save(addr)
                ok, raw, err, att = send_expect_ack(
                    fds[addr], frame, addr, 0x06, SAVE_REG, 0x01,
                    window=args.window, gap=args.gap)
                print(f"轴{addr} 保存参数: {'OK' if ok else '失败'}（{att} 次）"
                      + (f"  [{raw.hex(' ').upper()}]" if args.raw else ""))
                bad += not ok
            if bad:
                print("[结果] 有保存失败：RAM 里的 PID 已生效，但掉电可能丢失。",
                      file=sys.stderr)
                return 1
            print("[结果] 已保存到掉电不丢失参数。")
        else:
            print("\n[提示] 未加 --save：PID 只在 RAM 生效，掉电/重启会恢复旧值。"
                  "\n       确认效果后加 --save 保存，或稍后用 --save-only 保存。")
        return 0
    finally:
        mp.close_axes(fds)


if __name__ == "__main__":
    sys.exit(main())
