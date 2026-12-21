"""Static libusb for the comma 3, whose internal panda is on USB.

Only used on the device, when its OS image doesn't have the comma-deps-libusb package:
openpilot 1.0 needs that one for PC tools only, so an AGNOS image isn't expected to ship it.
Files are from comma-deps-libusb 1.0.29.post103 (manylinux_2_28_aarch64), libusb is LGPL-2.1, see COPYING.
"""
import os

DIR = os.path.dirname(os.path.abspath(__file__))
INCLUDE_DIR = os.path.join(DIR, "include")
LIB_DIR = os.path.join(DIR, "lib_aarch64")
