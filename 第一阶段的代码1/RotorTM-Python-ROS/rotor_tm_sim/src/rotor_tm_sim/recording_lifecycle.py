"""Send one graceful stop to an isolated recorder, even with repeated cleanup."""
import signal,threading
class GracefulStop:
 def __init__(self,process):self.process=process;self.lock=threading.Lock();self.requested=False
 def __call__(self):
  with self.lock:
   if self.requested:return
   self.requested=True
   if self.process.poll() is None:
    try:self.process.send_signal(signal.SIGINT)
    except ProcessLookupError:pass
