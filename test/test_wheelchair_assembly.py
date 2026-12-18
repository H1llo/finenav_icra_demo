"""Exercise the production executable, including normal ROS shutdown."""
import os
import signal
import subprocess
import sys
import tempfile
import time


def main(executable, config):
    with tempfile.TemporaryFile() as output:
        proc = subprocess.Popen(
            [executable, '--ros-args', '--params-file', config],
            env=dict(os.environ, ROS_DOMAIN_ID='107', ROS_LOCALHOST_ONLY='1'),
            stdout=output, stderr=subprocess.STDOUT)
        try:
            deadline = time.monotonic() + 15
            while proc.poll() is None and time.monotonic() < deadline:
                log = os.pread(output.fileno(), 1024 * 1024, 0).decode()
                if 'WheelchairNavigate ready (align, navigate, follow)' in log:
                    break
                time.sleep(0.1)
            else:
                raise RuntimeError('Wheelchair demo failed to start')
            time.sleep(0.3)
            proc.send_signal(signal.SIGINT)
            if proc.wait(timeout=8) != 0:
                raise RuntimeError(f'Abnormal shutdown: {proc.returncode}')
            if '[ERROR]' in log or 'Loaded 1 trees' not in log:
                raise RuntimeError('Plugin or tree loading failed')
        finally:
            if proc.poll() is None:
                proc.kill()
                proc.wait()
            output.seek(0)
            print(output.read().decode())


if __name__ == '__main__':
    main(*sys.argv[1:])
