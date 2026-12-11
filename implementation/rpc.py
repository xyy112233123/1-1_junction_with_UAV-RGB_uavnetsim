"""Line-oriented subprocess RPC with bounded waits and retained framework logs."""
import json
import subprocess
import threading
try:
    import queue
except ImportError:
    import Queue as queue


class RPC:
    def __init__(self, command, environment, logfile):
        self.log = open(str(logfile), 'w')
        self.process = subprocess.Popen(command, stdin=subprocess.PIPE, stdout=subprocess.PIPE,
                                        stderr=self.log, env=environment, universal_newlines=True, bufsize=1)
        self.responses = queue.Queue()
        self.reader = threading.Thread(target=self._read, daemon=True)
        self.reader.start()

    def _read(self):
        for line in self.process.stdout:
            try:
                result = json.loads(line)
            except ValueError:
                self.log.write(line)
                self.log.flush()
                continue
            if isinstance(result, dict) and 'ok' in result:
                self.responses.put(result)
        self.responses.put(dict(ok=False, error='Worker pipe closed'))

    def ask(self, row):
        self.process.stdin.write(json.dumps(row) + '\n')
        self.process.stdin.flush()
        try:
            result = self.responses.get(timeout=120)
        except queue.Empty:
            raise RuntimeError('Worker did not respond within 120 seconds')
        if not result['ok']:
            raise RuntimeError(result['error'])
        return result

    def close(self):
        if self.process.poll() is None:
            try:
                self.process.stdin.write('{"op":"close"}\n')
                self.process.stdin.flush()
                self.process.wait(timeout=20)
            except Exception:
                self.process.terminate()
                try:
                    self.process.wait(timeout=5)
                except subprocess.TimeoutExpired:
                    self.process.kill()
                    self.process.wait(timeout=5)
        self.reader.join(timeout=5)
        self.log.close()
