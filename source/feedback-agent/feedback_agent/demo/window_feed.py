"""Read bounded cached frames; capture owns a separate process and X connection."""
import io
import json
from pathlib import Path
import subprocess
import sys
import time
import os
import tempfile
import shutil


class WindowFeed:
    def __init__(self, output, launch_id, *, start=True, display=None):
        self.output = Path(output) / 'window-feed'
        self.output.mkdir(exist_ok=True)
        self.memory_buffer=None
        if start and os.name=='posix' and os.access('/dev/shm',os.W_OK):
            self.memory_buffer=tempfile.TemporaryDirectory(prefix='project01-frames-',dir='/dev/shm')
        self.live_output=Path(self.memory_buffer.name) if self.memory_buffer else self.output
        (self.output/'buffer.json').write_text(json.dumps(dict(path=str(self.live_output),memory=self.memory_buffer is not None)))
        self.process = None
        from PIL import Image, ImageDraw
        image = Image.new('RGB', (1000, 440), '#102820')
        draw = ImageDraw.Draw(image)
        draw.text((35, 190), 'Window capture unavailable. Execution is independent.', fill='white')
        buffer = io.BytesIO(); image.save(buffer, format='JPEG')
        self.placeholder = buffer.getvalue()
        if start:
            from .background_display import display_environment
            environment=display_environment(display) if display else None
            with (self.output / 'capture.log').open('x') as log:
                self.process = subprocess.Popen([sys.executable, str(Path(__file__).with_name('window_capture.py')),
                    '--output', str(self.live_output), '--launch-id', launch_id], stdout=log, stderr=subprocess.STDOUT,env=environment)

    def image(self, key):
        if key not in ('gazebo', 'rviz'): raise ValueError('INVALID_WINDOW_KEY')
        try:
            status = json.loads((self.live_output / 'status.json').read_text())
            frame = self.live_output / (key + '.jpg')
            age = time.time() - frame.stat().st_mtime
            if status.get(key, {}).get('available') is not True or not 0 <= age <= 2 or frame.stat().st_size > 5_000_000:
                return self.placeholder
            return frame.read_bytes()
        except (OSError, ValueError): return self.placeholder

    def last_frame(self, key):
        if key not in ('gazebo', 'rviz'): raise ValueError('INVALID_WINDOW_KEY')
        try:
            frame = self.live_output / (key + '.jpg')
            stat = frame.stat()
            if stat.st_size > 5_000_000: return None, None
            return frame.read_bytes(), stat.st_mtime
        except OSError: return None, None

    def available(self, key):
        try:
            status = json.loads((self.live_output / 'status.json').read_text())
            stamp = (self.live_output / (key + '.jpg')).stat().st_mtime
            return status.get(key, {}).get('available') is True and 0 <= time.time() - stamp <= 2
        except (OSError, ValueError): return False

    def close(self):
        if self.process is not None and self.process.poll() is None:
            self.process.terminate()
            try: self.process.wait(timeout=2)
            except subprocess.TimeoutExpired:
                self.process.kill(); self.process.wait(timeout=2)
        if self.memory_buffer:
            for name in ('gazebo.jpg','rviz.jpg','status.json'):
                if (self.live_output/name).exists():shutil.copy2(self.live_output/name,self.output/name)
            self.memory_buffer.cleanup();self.memory_buffer=None
        (self.output / 'cleanup.json').write_text(json.dumps(dict(
            pid=None if self.process is None else self.process.pid,
            alive=self.process is not None and self.process.poll() is None)))
