#!/usr/bin/env python3
"""Read-only terminal view of D2 journal: update velocity in place, retain events."""
import os
import re
import shutil
import signal
import subprocess
import sys


NUMBER = r'-?\d+\.\d{2}'
TRIPLE = NUMBER + '/' + NUMBER + '/' + NUMBER
STATUS = re.compile(r'\[INFO\]\s+(RL Controller \[D2\] req:' + TRIPLE +
                    r' applied:' + TRIPLE + r'(?: ->(?:Stand|Down))?(?: \[Paused\])?)\s*$')


class Display:
    def __init__(self, stream):
        self.stream = stream
        self.active = False

    def line(self, text):
        text = text.rstrip('\r\n')
        match = STATUS.search(text)
        if match:
            status = match.group(1)
            width = max(0, shutil.get_terminal_size((80, 24)).columns - 1)
            if len(status) > width:
                status = status.replace('RL Controller [D2]', 'RL [D2]', 1)
            if len(status) > width:
                status = status.replace('RL [D2]', 'RL', 1).replace('req:', 'r:', 1).replace('applied:', 'a:', 1)
            self.stream.write('\r\033[2K' + status[:width])
            self.active = True
        else:
            # Events end the live line, so warnings and state changes remain visible.
            self.stream.write(('\r\033[2K' if self.active else '') + text + '\n')
            self.active = False
        self.stream.flush()

    def finish(self):
        if self.active:
            self.stream.write('\n')
            self.stream.flush()
            self.active = False


class ViewerStopped(Exception):
    pass


def main():
    args = sys.argv[1:]
    # Redirecting to a file/pipe preserves the native journal format and every entry.
    if not sys.stdout.isatty() or os.environ.get('TERM', 'dumb') == 'dumb':
        os.execv('/usr/bin/journalctl', ['journalctl', *args])

    def stop(signum, _frame):
        raise ViewerStopped(signum)

    for sig in (signal.SIGINT, signal.SIGTERM, signal.SIGHUP):
        signal.signal(sig, stop)
    child = None
    display = Display(sys.stdout)
    try:
        child = subprocess.Popen(['/usr/bin/journalctl', *args, '--no-pager', '--full'],
                                 stdout=subprocess.PIPE, stderr=subprocess.STDOUT,
                                 text=True, encoding='utf-8', errors='replace', bufsize=1,
                                 start_new_session=True,
                                 env={**os.environ, 'SYSTEMD_COLORS': '0', 'SYSTEMD_URLIFY': '0'})
        for line in child.stdout:
            display.line(line)
        code = child.wait()
        return code if code >= 0 else 128 - code
    except ViewerStopped as stopped:
        return 128 + stopped.args[0]
    except BrokenPipeError:
        return 0
    finally:
        for sig in (signal.SIGINT, signal.SIGTERM, signal.SIGHUP):
            signal.signal(sig, signal.SIG_IGN)
        # Terminate only this viewer's journal reader, never the robot's service.
        if child is not None:
            if child.poll() is None:
                child.terminate()
                try:
                    child.wait(timeout=2)
                except subprocess.TimeoutExpired:
                    child.kill()
                    child.wait()
            child.stdout.close()
        try:
            display.finish()
        except BrokenPipeError:
            pass


if __name__ == '__main__':
    raise SystemExit(main())
