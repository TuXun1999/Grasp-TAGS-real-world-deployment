"""Persistent snapshot picker in its own process; control never waits for Tk."""

import multiprocessing as mp
from queue import Empty, Full
import time

from goal_snapshot import SelectedGoal, DEFAULT_NEGATIVE_X_DISTANCE_M, DEFAULT_POSITIVE_X_DISTANCE_M


class SnapshotGoalPicker:
    def __init__(self, snapshot, *, max_distance_m=DEFAULT_POSITIVE_X_DISTANCE_M,
                 negative_max_distance_m=DEFAULT_NEGATIVE_X_DISTANCE_M, allow_positive=True):
        if snapshot.path is None:
            raise ValueError("Save the snapshot before opening its goal session.")
        self.snapshot = snapshot
        context = mp.get_context("spawn")
        self._goals = context.Queue(maxsize=1)
        self._statuses = context.Queue(maxsize=32)
        self._stop = context.Event()
        self._closed = False
        ready, child_ready = context.Pipe(duplex=False)
        self._process = context.Process(
            target=_run_picker,
            args=(str(snapshot.path), max_distance_m, negative_max_distance_m, allow_positive,
                  self._goals, self._statuses, self._stop, child_ready), daemon=True)
        try:
            self._process.start()
            child_ready.close()
            if not ready.poll(15.):
                raise RuntimeError("Snapshot goal picker did not open within 15 seconds.")
            error = ready.recv()
            if error is not None:
                raise RuntimeError(f"Cannot open snapshot goal picker: {error}")
        except Exception:
            self.close()
            raise
        finally:
            ready.close()
            child_ready.close()

    @property
    def is_open(self):
        return not self._closed and not self._stop.is_set() and self._process.is_alive()

    def poll_goal(self):
        """Return one accepted absolute camera target, or immediately return None."""
        try:
            x = self._goals.get_nowait()
        except Empty:
            return None
        return SelectedGoal((float(x), 0., 0.), self.snapshot)

    def wait_for_goal(self):
        """Only used before robot preparation; the active controller polls instead."""
        while self.is_open:
            selection = self.poll_goal()
            if selection is not None:
                return selection
            time.sleep(.05)
        return None

    def set_status(self, text, *, busy):
        try:
            self._statuses.put_nowait({"text": text, "busy": busy})
        except Full:
            pass

    def close(self):
        if self._closed:
            return
        self._closed = True
        self._stop.set()
        if self._process.pid is not None:
            self._process.join(timeout=1.)
            if self._process.is_alive():
                self._process.terminate()
                self._process.join(timeout=1.)
        for queue in (self._goals, self._statuses):
            queue.cancel_join_thread()
            queue.close()


def _run_picker(path, maximum, negative_maximum, allow_positive, goals, statuses, stop, ready):
    import signal
    from goal_snapshot import GoalSnapshot, select_goal

    signal.signal(signal.SIGINT, signal.SIG_IGN)

    def submit(selection):
        goals.put_nowait(selection.pose_snapshot[0])

    def poll():
        if stop.is_set():
            return {"close": True}
        try:
            return statuses.get_nowait()
        except Empty:
            return None

    def opened():
        ready.send(None)
        ready.close()

    try:
        select_goal(GoalSnapshot.load(path), max_distance_m=maximum, allow_positive=allow_positive,
                    negative_max_distance_m=negative_maximum,
                    on_submit=submit, poll_status=poll, on_ready=opened)
    except Exception as error:
        import sys
        print(f"Snapshot goal picker closed after an error: {error}", file=sys.stderr, flush=True)
        try:
            ready.send(str(error))
        except (OSError, ValueError):
            pass
    finally:
        ready.close()
        stop.set()
