"""Bounded nonblocking serial trace; recording failure is surfaced to bridge stop logic."""
import json
import queue
import threading
import time
import uuid
from datetime import datetime, timezone
from zoneinfo import ZoneInfo

class TraceRecorder:
    def __init__(self, folder):
        folder.mkdir(parents=True, exist_ok=True)
        stamp=datetime.now(ZoneInfo('Asia/Singapore')).strftime('%Y%m%d_%H%M%S')
        self.path=folder/f'follow_{stamp}_{uuid.uuid4().hex[:8]}.jsonl'
        self.stream=self.path.open('x',encoding='utf-8')
        self.queue=queue.Queue(maxsize=4096)
        self.error=''
        self.closed=False
        self.worker=threading.Thread(target=self._write,daemon=True)
        self.worker.start()
    def put(self, kind, line):
        if self.error or self.closed:return
        item=dict(utc=datetime.now(timezone.utc).isoformat(),monotonic_s=time.monotonic(),kind=kind,line=line)
        try:self.queue.put_nowait(item)
        except queue.Full:self.error='日志队列已满，记录不完整'
    def _write(self):
        try:
            while True:
                item=self.queue.get()
                if item is None:break
                self.stream.write(json.dumps(item,ensure_ascii=False)+'\n')
                self.stream.flush()
        except Exception as exc:self.error=str(exc)
        finally:self.stream.close()
    def close(self):
        if self.closed:return
        self.closed=True
        try:self.queue.put(None,timeout=1)
        except queue.Full:self.error=self.error or '日志关闭时队列已满'
        self.worker.join(timeout=2)
        if self.worker.is_alive():self.error=self.error or '日志线程未及时结束'
