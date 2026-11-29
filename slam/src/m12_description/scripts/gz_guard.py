#!/usr/bin/env python3
"""Chạy một tiến trình con (gz sim, bridge) dưới launch, để tắt sạch và nhanh.

Dùng: gz_guard.py [--name TÊN] [--kill-after GIÂY] [--tolerate-segv] [--tolerate-abort-on-stop]
                  -- LỆNH ...

- Tiến trình con ở process group riêng. Tín hiệu tắt đầu tiên (SIGINT/SIGTERM: Ctrl-C ở terminal,
  hoặc launch gửi) được chuyển tiếp đúng một lần; các tín hiệu sau bị bỏ qua.
- Sau tín hiệu tắt, tiến trình con có --kill-after giây (mặc định 4, nhỏ hơn 5 s launch chờ trước
  khi leo thang) để thoát, quá hạn thì bị SIGKILL. Lý do: server `gz sim` hay treo sau SIGINT
  (bài học 4 trong slam/docs/ROADMAP.md); GUI và parameter_bridge thỉnh thoảng treo khi tắt cùng
  lúc với server (Phase 1). --kill-after 0: SIGKILL ngay, không gửi SIGINT.
- Chống mồ côi (PR_SET_PDEATHSIG): launch chết (kể cả bị SIGKILL) thì guard nhận SIGTERM và tắt
  tiến trình con như trên; guard chết (kể cả bị SIGKILL) thì kernel SIGKILL tiến trình con.
- --tolerate-segv: tiến trình con chết vì SIGSEGV thì coi là thoát bình thường (mã 0) và in cảnh
  báo. Dùng cho engine ogre (ogre1): thư viện luôn segfault khi huỷ scene lúc tắt
  (OgreMeshFactory::ClearMaterialsCache, slam/docs/acceptance/phase0.md).
- --tolerate-abort-on-stop: tiến trình con chết vì SIGABRT **sau** tín hiệu tắt thì coi là thoát
  bình thường (mã 0) và in cảnh báo. SIGABRT lúc đang chạy vẫn là lỗi. Dùng cho slam_toolbox
  2.8.5: thỉnh thoảng một luồng của nó gọi sleep sau khi context ROS đã đóng, ném
  "context cannot be slept with because it's invalid" rồi abort (ROADMAP bài học 37).
- Sau tín hiệu tắt, tiến trình con chết vì SIGINT/SIGTERM hoặc bị guard SIGKILL cũng tính là
  thoát bình thường (mã 0).
"""

import argparse
import ctypes
import os
import signal
import subprocess
import sys
import time

PR_SET_PDEATHSIG = 1


def _set_pdeathsig(sig):
    ctypes.CDLL('libc.so.6', use_errno=True).prctl(PR_SET_PDEATHSIG, sig)


def _make_child_setup(parent_pid):
    def setup():
        os.setpgrp()
        _set_pdeathsig(signal.SIGKILL)
        # Guard đã chết trước khi prctl có hiệu lực: không chạy tiếp.
        if os.getppid() != parent_pid:
            os._exit(1)
    return setup


def main():
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument('--name', default='guard')
    ap.add_argument('--kill-after', type=float, default=4.0)
    ap.add_argument('--tolerate-segv', action='store_true')
    ap.add_argument('--tolerate-abort-on-stop', action='store_true')
    ap.add_argument('cmd', nargs=argparse.REMAINDER)
    args = ap.parse_args()
    cmd = args.cmd[1:] if args.cmd[:1] == ['--'] else args.cmd
    if not cmd:
        ap.error('thiếu lệnh sau --')
    tag = f'[gz_guard:{args.name}]'

    launcher = os.getppid()
    _set_pdeathsig(signal.SIGTERM)
    if os.getppid() != launcher:  # launch đã chết trước khi prctl có hiệu lực
        return 1

    child = subprocess.Popen(cmd, preexec_fn=_make_child_setup(os.getpid()))
    stop_time = None
    killed = False

    def kill_child(reason):
        nonlocal killed
        if not killed:
            killed = True
            print(f'{tag} {reason}: gửi SIGKILL', flush=True)
            child.kill()

    def on_stop(sig, _frame):
        nonlocal stop_time
        if stop_time is not None:
            return
        stop_time = time.monotonic()
        if args.kill_after <= 0:
            kill_child('tắt ngay (--kill-after 0)')
            return
        try:
            child.send_signal(sig)
        except ProcessLookupError:
            pass

    signal.signal(signal.SIGINT, on_stop)
    signal.signal(signal.SIGTERM, on_stop)

    while True:
        try:
            rc = child.wait(timeout=0.2)
            break
        except subprocess.TimeoutExpired:
            if stop_time is not None and time.monotonic() - stop_time > args.kill_after:
                kill_child(f'[WARN] chưa thoát sau {args.kill_after:g} s kể từ tín hiệu tắt')

    if rc >= 0:
        return rc
    sig = -rc
    if (sig == signal.SIGKILL and killed) or (
            stop_time is not None and sig in (signal.SIGINT, signal.SIGTERM)):
        return 0  # chết vì chính tín hiệu tắt
    if sig == signal.SIGSEGV and args.tolerate_segv:
        when = ('khi tắt' if stop_time is not None
                else 'không do launch yêu cầu tắt (có thể do đóng cửa sổ)')
        print(f'{tag} [WARN] tiến trình con segfault {when}: giới hạn đã biết của engine ogre '
              f'(Phase 0). Coi như thoát bình thường.', flush=True)
        return 0
    if sig == signal.SIGABRT and args.tolerate_abort_on_stop and stop_time is not None:
        print(f'{tag} [WARN] tiến trình con abort khi tắt: lỗi đã biết của slam_toolbox lúc đóng '
              f'context (ROADMAP bài học 37). Coi như thoát bình thường.', flush=True)
        return 0
    print(f'{tag} tiến trình con chết vì tín hiệu {signal.Signals(sig).name}',
          file=sys.stderr, flush=True)
    return 128 + sig


if __name__ == '__main__':
    code = main()
    # Launch có thể gửi thêm SIGINT ngay lúc guard đang thoát; khi đó Python đã trả trình xử lý
    # tín hiệu về mặc định và guard chết vì SIGINT (mã -2). Bỏ qua tín hiệu, thoát thẳng.
    signal.signal(signal.SIGINT, signal.SIG_IGN)
    signal.signal(signal.SIGTERM, signal.SIG_IGN)
    sys.stdout.flush()
    sys.stderr.flush()
    os._exit(code)
