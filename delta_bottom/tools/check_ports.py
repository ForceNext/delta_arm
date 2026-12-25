"""只读检查每路预期地址的 0x2A 实时位置，全部通过返回 0。"""
import os
import termios

import motor_ports as mp
import probe_bus as pb
from read_pid import bottom_alive


def main():
    if bottom_alive():
        print("请先停止 delta_bottom，避免串口冲突")
        return 1
    passed = True
    for addr, path in mp.devices((1, 2, 3)).items():
        try:
            fd = mp.open_port(path, 256000)
            try:
                termios.tcflush(fd, termios.TCIFLUSH)
                raw, _, result = pb.probe(fd, addr, 0x2A, 2, 0.08, strict=True,
                                          byte_timeout_s=0.012)
                if result.startswith("OK") and raw[2] != 4:
                    result = "位置数据长度错误"
            finally:
                os.close(fd)
        except (OSError, termios.error) as e:
            result = str(e)
        print(f"{path} 地址 {addr}: {result}")
        passed &= result.startswith("OK")
    return 0 if passed else 1


if __name__ == "__main__":
    raise SystemExit(main())
