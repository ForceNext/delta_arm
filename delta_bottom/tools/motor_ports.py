"""按电机地址打开独立串口，显式 --dev 时使用单总线。"""
import os
import sys
import termios
import probe_bus as pb


def devices(axes, dev=None):
    if not dev and any(a not in (1, 2, 3) for a in axes):
        raise ValueError("地址 1~3 之外请指定 --dev")
    return {a: dev or f"/dev/ttyACM{a-1}" for a in axes}


def open_axes(paths, baud):
    opened = {}
    try:
        for path in dict.fromkeys(paths.values()):
            opened[path] = open_port(path, baud)
        return {a: opened[path] for a, path in paths.items()}
    except Exception:
        close_axes(opened)
        raise


def close_axes(fds):
    for fd in set(fds.values()):
        os.close(fd)


def open_port(dev, baud):
    """打开串口：原始模式 + 8N1 + 任意波特率，返回 fd"""
    fd = os.open(dev, os.O_RDWR | os.O_NOCTTY | os.O_NONBLOCK)
    try:
        configure(fd, baud)
    except Exception:
        os.close(fd)
        raise
    return fd


def configure(fd, baud):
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
