import tempfile
import threading
import unittest
from pathlib import Path
from types import SimpleNamespace
from urllib.request import Request,urlopen
from feedback_agent.demo.carla_console import make_server


class VideoHttpTests(unittest.TestCase):
    def test_head_and_partial_content_for_mobile_player(self):
        with tempfile.TemporaryDirectory() as folder:
            root=Path(folder)/'session';root.mkdir();(root.parent/'demo.mp4').write_bytes(b'0123456789')
            server=make_server(SimpleNamespace(root=root));thread=threading.Thread(target=server.serve_forever)
            thread.start();url='http://127.0.0.1:'+str(server.server_port)+'/demo.mp4'
            try:
                with urlopen(Request(url,method='HEAD')) as response:
                    self.assertEqual(response.headers['Content-Length'],'10')
                    self.assertEqual(response.headers['Accept-Ranges'],'bytes')
                with urlopen(Request(url,headers={'Range':'bytes=2-5'})) as response:
                    self.assertEqual(response.status,206);self.assertEqual(response.read(),b'2345')
            finally:server.shutdown();server.server_close();thread.join()
