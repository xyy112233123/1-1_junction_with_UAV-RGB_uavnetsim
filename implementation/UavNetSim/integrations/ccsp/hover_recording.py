"""Bounded, ordered recording worker. Backpressure and write failures are visible."""
from collections import deque
from concurrent.futures import ThreadPoolExecutor


class OrderedWriter:
    def __init__(self, capacity=2):
        if capacity < 1:
            raise ValueError('Recording capacity must be positive')
        self.capacity = capacity
        self.pending = deque()
        self.executor = ThreadPoolExecutor(max_workers=1, thread_name_prefix='hover-recording')
        self.closed = False

    def submit(self, function, *args):
        if self.closed:
            raise RuntimeError('Recorder already closed')
        if len(self.pending) >= self.capacity:
            self.pending.popleft().result()
        self.pending.append(self.executor.submit(function, *args))

    def close(self):
        if self.closed:
            return
        self.closed = True
        try:
            for future in self.pending:
                future.result()
        finally:
            self.executor.shutdown(wait=True)
