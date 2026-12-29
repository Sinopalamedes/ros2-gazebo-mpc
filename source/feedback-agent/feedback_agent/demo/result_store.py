"""Persistent task records and self-contained offline reports, without live endpoints."""
import base64
import html
import json
from pathlib import Path
import re
import threading


class ResultStore:
    def __init__(self, root):
        self.root = Path(root) / 'tasks'
        self.root.mkdir(parents=True, exist_ok=True)
        self._summaries = None
        self._index_lock = threading.RLock()

    def directory(self, task_id):
        if not isinstance(task_id, str) or not re.fullmatch('[a-f0-9]{32}', task_id):
            raise ValueError('INVALID_TASK_ID')
        return self.root / task_id

    @staticmethod
    def _summary(value):
        return {k: value.get(k) for k in ('task_id', 'target', 'state', 'reason', 'saved_at')}

    def list(self, *, refresh=False):
        """Single-owner index; external file changes require refresh or reopening.

        UI polling must not rescan mounted-drive task files under Runtime's lock.
        """
        with self._index_lock:
            if self._summaries is None or refresh:
                rows = []
                for p in self.root.glob('*/view.json'):
                    try: rows.append(self._summary(json.loads(p.read_text(encoding='utf-8'))))
                    except (OSError, ValueError): pass
                self._summaries = rows
            return sorted((dict(row) for row in self._summaries),
                          key=lambda r: r.get('saved_at', ''), reverse=True)

    def load(self, task_id):
        return json.loads((self.directory(task_id) / 'view.json').read_text(encoding='utf-8'))

    def save(self, view, frames):
        directory = self.directory(view['task_id'])
        directory.mkdir(exist_ok=True)
        target = directory / 'view.json'
        if target.exists(): raise ValueError('RESULT_ALREADY_SAVED')
        target.write_text(json.dumps(view, ensure_ascii=False, indent=2, allow_nan=False), encoding='utf-8')
        with self._index_lock:
            if self._summaries is not None:
                self._summaries.append(self._summary(view))
        for key, data in frames.items():
            if key not in ('gazebo', 'rviz'): raise ValueError('INVALID_FRAME_KEY')
            (directory / (key + '.jpg')).write_bytes(data)
        (directory / 'report.html').write_text(self.report(view['task_id']), encoding='utf-8')

    def report(self, task_id):
        directory = self.directory(task_id)
        value = self.load(task_id)
        images = []
        checks = [json.loads(p.read_text(encoding='utf-8')) for p in sorted(directory.glob('stop-check-*.json'))]
        check_html = ('<h2>后续停稳核验记录（不改写原任务结果）</h2><pre>'
                      + html.escape(json.dumps(checks, ensure_ascii=False, indent=2)) + '</pre>') if checks else ''
        for key in ('gazebo', 'rviz'):
            frame = directory / (key + '.jpg')
            if frame.exists():
                data = base64.b64encode(frame.read_bytes()).decode()
                images.append(f'<section><h2>{key} · 历史快照</h2><img style="width:100%" src="data:image/jpeg;base64,{data}"></section>')
        summary = ''.join('<tr><th>' + label + '</th><td>' + html.escape(str(value.get(key, '未知'))) + '</td></tr>'
                          for key, label in [('task_id','任务'), ('target','目标'), ('state','结果'),
                                            ('reason','原因'), ('stop_verified','原任务停稳核验'), ('saved_at','保存时间（UTC）')])
        paths = []
        for key, color in [('reference', '#9da992'), ('trajectory', '#168f6a')]:
            points = ' '.join(f'{25 + p[0]*55:.2f},{225-p[1]*35:.2f}' for p in value.get(key, []))
            if points: paths.append(f'<polyline points="{points}" fill="none" stroke="{color}" stroke-width="3"/>')
        plot = '<svg viewBox="0 0 700 250" style="width:100%;background:#eff5f0">' + ''.join(paths) + '</svg>'
        return ('<!doctype html><meta charset="utf-8"><title>P2任务离线结果</title>'
                '<style>body{max-width:1300px;margin:24px auto;padding:16px;font-family:sans-serif;color:#183f33}'
                'td,th{padding:7px;text-align:left}td{word-break:break-all}pre{white-space:pre-wrap;word-break:break-all}'
                '.images{display:grid;grid-template-columns:1fr 1fr;gap:18px}@media(max-width:800px){.images{display:block}}</style>'
                '<h1>P2任务结果 · 离线记录</h1><p>以下为已保存的历史结果和快照，不表示车辆当前状态。</p><table>'
                + summary + '</table><h2>规划参考与实际反馈轨迹</h2>' + plot + check_html + '<div class="images">'
                + ''.join(images) + '</div><details><summary>展开结构化原始记录</summary><pre>'
                + html.escape(json.dumps(value, ensure_ascii=False, indent=2)) + '</pre></details>')
