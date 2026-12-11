"""Exercise native child failure without touching CARLA."""
import json
from pathlib import Path
import re
import signal
import subprocess
import sys
import tempfile
import time
import unittest
import urllib.request

ROOT=Path(__file__).resolve().parents[2]

class LauncherFailureTest(unittest.TestCase):
    def setUp(self):
        self.temp=tempfile.TemporaryDirectory();self.addCleanup(self.temp.cleanup)
        self.root=Path(self.temp.name);self.scene=self.root/'scene.xml';self.scene.touch()
        self.fake=self.root/'fake-python'
        self.fake.write_text('#!/usr/bin/python3\nimport os,signal,resource\nresource.setrlimit(resource.RLIMIT_CORE,(0,0))\nprint("simulated CARLA native timeout",flush=True)\nos.kill(os.getpid(),signal.SIGABRT)\n')
        self.fake.chmod(0o755)
        self.output=self.root/'run'
        self.command=[sys.executable,str(ROOT/'integrations/ccsp/run_live.py'),'--python',str(self.fake),'--scene',str(self.scene),'--port','0','--output',str(self.output),'--seconds','5']

    def test_native_abort_is_recorded_with_console_output(self):
        run=subprocess.run(self.command+['--exit-when-done'],capture_output=True,text=True,timeout=15)
        self.assertEqual(run.returncode,1)
        failure=json.loads((self.output/'launcher_failure.json').read_text())
        self.assertEqual(failure['exit_code'],-signal.SIGABRT)
        self.assertTrue((Path(failure['case'])/'run_failure.json').exists())
        self.assertIn('simulated CARLA native timeout',(self.output/'01-3cars-5s.log').read_text())

    def test_failure_viewer_stays_online_until_user_interrupts(self):
        child=subprocess.Popen(self.command,stdout=subprocess.PIPE,stderr=subprocess.STDOUT,text=True)
        try:
            first=child.stdout.readline();url=re.search(r'http://127.0.0.1:\d+/',first).group(0)
            deadline=time.monotonic()+10
            while True:
                snapshot=json.load(urllib.request.urlopen(url+'api/snapshot',timeout=2))
                if snapshot.get('finished'):break
                if time.monotonic()>deadline:self.fail('Failure did not reach viewer')
                time.sleep(.05)
            self.assertEqual(snapshot['result_status'],'failed')
            self.assertIn('-6',snapshot['failure'])
            self.assertIsNone(child.poll())
        finally:
            if child.poll() is None:child.send_signal(signal.SIGINT)
            child.communicate(timeout=10)

if __name__=='__main__':unittest.main()
