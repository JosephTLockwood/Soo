"""PyInstaller entry point for the ARC3D desktop app."""

import multiprocessing
import sys

from arc3d_krl.app.__main__ import main

if __name__ == "__main__":
    # The STEP reader runs in a child process (arc3d_krl/slicer.py); in the frozen exe that
    # child starts this same exe, and freeze_support() makes it run the reader, not the app.
    multiprocessing.freeze_support()
    sys.exit(main())
