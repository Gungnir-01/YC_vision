"""Small runtime compatibility helpers shared by the ``armor_obb`` scripts.

Two environment issues are handled here so the kit runs unchanged on both a
normal GPU training machine and restricted containers / CI sandboxes:

1. **Offline default** -- ``YOLO_OFFLINE=1`` is set before Ultralytics is
   imported, so Ultralytics never attempts pip auto-updates, font downloads,
   dataset downloads or other hidden network access.  Export your own training
   machine configuration explicitly if you want it to phone home; nothing in
   this kit needs network access except the optional torchvision ImageNet
   weight download (``--backbone-weights imagenet``), which is controlled by
   torchvision and happens only if the file is not already cached.

2. **Serial data-scan fallback** -- Ultralytics scans OBB labels/images with
   ``multiprocessing.pool.ThreadPool``, which still creates POSIX semaphores in
   ``/dev/shm``.  Some containers/sandboxes forbid that (``PermissionError`` on
   ``Semaphore``), even though a plain serial loop would work.  If a semaphore
   probe fails, the ``ThreadPool`` symbols used by
   ``ultralytics.data.{dataset,base,loaders}`` are replaced with a minimal
   serial shim (same ``imap``/``map`` API).  On a normal machine this is a
   no-op.  The scripts also clamp DataLoader ``workers`` to 0 when the
   fallback is active.
"""

from __future__ import annotations

import os
from typing import Any, Iterable, Iterator

__all__ = ["configure_ultralytics_runtime", "serial_pool_active"]


class _SerialPool:
    """Drop-in subset of ``multiprocessing.pool.ThreadPool`` that runs serially."""

    def __init__(self, processes: int | None = None, *args: Any, **kwargs: Any) -> None:
        self.processes = processes

    def __enter__(self) -> "_SerialPool":
        return self

    def __exit__(self, *exc_info: Any) -> bool:
        return False

    def imap(self, func, iterable: Iterable, chunksize: int = 1) -> Iterator:
        return (func(item) for item in iterable)

    def map(self, func, iterable: Iterable, chunksize: int = 1) -> list:
        return [func(item) for item in iterable]

    def starmap(self, func, iterable: Iterable, chunksize: int = 1) -> list:
        return [func(*item) for item in iterable]

    def close(self) -> None:
        pass

    def join(self) -> None:
        pass


_SERIAL_POOL_ACTIVE = False


def serial_pool_active() -> bool:
    """True if the serial ThreadPool fallback was installed in this process."""
    return _SERIAL_POOL_ACTIVE


def _semaphores_available() -> bool:
    """Probe whether POSIX semaphores (``mp.Lock``) can be created."""
    try:
        import multiprocessing as mp

        lock = mp.Lock()
        try:
            lock.release()
        except Exception:
            pass
        return True
    except Exception:
        return False


def configure_ultralytics_runtime(
    offline: bool = True, serial_pool_fallback: bool = True, verbose: bool = True
) -> dict[str, Any]:
    """Apply the offline default and (if needed) the serial scanning fallback.

    Call this **before** importing ``ultralytics`` submodules (all scripts in
    this directory do).  Returns a small dict describing what was applied.
    """
    global _SERIAL_POOL_ACTIVE

    if offline:
        os.environ.setdefault("YOLO_OFFLINE", "1")

    info: dict[str, Any] = {
        "offline": os.environ.get("YOLO_OFFLINE"),
        "serial_pool": False,
    }

    if not serial_pool_fallback or _semaphores_available():
        info["serial_pool"] = _SERIAL_POOL_ACTIVE
        return info

    # Import lazily so YOLO_OFFLINE is already in the environment.
    import ultralytics.data.base as data_base
    import ultralytics.data.dataset as data_dataset
    import ultralytics.data.loaders as data_loaders

    for module in (data_base, data_dataset, data_loaders):
        if hasattr(module, "ThreadPool"):
            module.ThreadPool = _SerialPool

    _SERIAL_POOL_ACTIVE = True
    info["serial_pool"] = True
    if verbose:
        print(
            "[compat] POSIX semaphores are unavailable in this environment "
            "(restricted /dev/shm?); Ultralytics dataset scanning falls back to serial mode. "
            "DataLoader workers are forced to 0."
        )
    return info
