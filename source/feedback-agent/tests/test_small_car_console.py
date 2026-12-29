from html.parser import HTMLParser
import json
from pathlib import Path
import shutil
import subprocess
import unittest

from feedback_agent.demo.workspace_console import HTML


class Elements(HTMLParser):
    def __init__(self):
        super().__init__()
        self.ids = []

    def handle_starttag(self, tag, attrs):
        values = dict(attrs)
        if 'id' in values:
            self.ids.append(values['id'])


class SmallCarConsoleTests(unittest.TestCase):
    def test_project_identity_and_standard_sections(self):
        self.assertIn('项目01 · 自动驾驶小车联调控制台', HTML)
        for identifier in ('console-speed', 'console-rms', 'console-max', 'console-goal',
                           'diagnostic-chart', 'diagnostic-metric'):
            self.assertIn('id="' + identifier + '"', HTML)
        self.assertIn('Nav2待集成', HTML)
        self.assertIn('控制台采样', HTML)

    def test_existing_controls_remain_unique(self):
        parsed = Elements()
        parsed.feed(HTML)
        for identifier in ('world', 'nav-plan', 'nav-start', 'cancel', 'nav-map',
                           'rv', 'gz', 'close_p1', 'exit', 'nav-sx', 'nav-gx'):
            with self.subTest(identifier=identifier):
                self.assertEqual(parsed.ids.count(identifier), 1)
        self.assertEqual(len(parsed.ids), len(set(parsed.ids)))

    def test_primary_view_precedes_metrics_paths_and_diagnostics(self):
        self.assertLess(HTML.index('id="gazebo-view"'), HTML.index('id="console-stats"'))
        self.assertLess(HTML.index('id="console-stats"'), HTML.index('id="route-view"'))
        self.assertLess(HTML.index('id="route-view"'), HTML.index('id="diagnostic-view"'))

    def test_single_page_console_has_accessible_simulation_tabs(self):
        self.assertIn('id="simulation-tabs"', HTML)
        self.assertIn('aria-controls="gazebo-view"', HTML)
        self.assertIn('aria-controls="rviz-view"', HTML)
        self.assertIn('id="simulation-view"', HTML)
        self.assertIn('id="console-settings"', HTML)

    def test_both_simulation_images_fill_the_tab_viewport(self):
        self.assertIn('#gz-stage img,#rv-stage img{object-fit:cover}', HTML)


@unittest.skipUnless(shutil.which('node'), 'Requires Node.js for console JavaScript regressions')
class ConsoleTelemetryTests(unittest.TestCase):
    def run_js(self, source):
        path = Path(__file__).resolve().parents[1] / 'feedback_agent/demo/small_car_telemetry.js'
        result = subprocess.run(['node', '-e', 'const t=require(' + json.dumps(str(path)) + ');' + source],
                                capture_output=True, text=True, timeout=10)
        self.assertEqual(result.returncode, 0, result.stderr)
        return json.loads(result.stdout)

    def test_projection_signed_error_and_heading_wrap(self):
        value = self.run_js("console.log(JSON.stringify(t.pathError({x_m:1,y_m:.2,yaw_rad:0},[[0,0],[2,0]])))")
        self.assertAlmostEqual(value['lateral'], .2)
        self.assertAlmostEqual(value['heading'], 0)
        value = self.run_js("console.log(JSON.stringify(t.pathError({x_m:1,y_m:-.2,yaw_rad:Math.PI*2},[[0,0],[2,0]])))")
        self.assertAlmostEqual(value['lateral'], -.2)
        self.assertAlmostEqual(value['heading'], 0)

    def test_missing_reference_remains_unknown(self):
        self.assertIsNone(self.run_js("console.log(JSON.stringify(t.pathError({x_m:0,y_m:0},[[0,0],[0,0]])))"))

    def test_deduplication_stale_samples_identity_and_bound(self):
        result = self.run_js('''
const b={};const s={identity:{run_id:'run'},tracking:{mode:'execution',task_id:'task',vehicle_live:true,
 observation_id:'one',sim_time_s:1,vehicle:{x_m:1,y_m:0,speed_mps:.4},local_path:[[0,0],[2,0]]}};
t.append(b,s,2);t.append(b,s,2);const duplicate=b.rows.length;
s.tracking.vehicle_live=false;s.tracking.sim_time_s=2;s.tracking.observation_id='two';t.append(b,s,2);const stale=b.rows.length;
s.tracking.vehicle_live=true;t.append(b,s,2);s.tracking.sim_time_s=3;s.tracking.observation_id='three';t.append(b,s,2);
const bounded=b.rows.map(r=>r.time);s.identity.run_id='new';t.append(b,s,2);
console.log(JSON.stringify({duplicate,stale,bounded,reset:b.rows.length,heading:b.rows[0].heading}));''')
        self.assertEqual(result, {'duplicate': 1, 'stale': 1, 'bounded': [2, 3], 'reset': 1, 'heading': None})
