"""Keep Tcl finalization on the thread that created the test window."""
import gc
import unittest


class TkTestCase(unittest.TestCase):
    def doCleanups(self):
        try:
            return super().doCleanups()
        finally:
            # destroy() removes widgets, but mock call histories and callbacks
            # can still retain the interpreter in cycles. A subsequent replay
            # worker must never be the one to collect those cycles.
            self.app = self.root = None
            gc.collect()
