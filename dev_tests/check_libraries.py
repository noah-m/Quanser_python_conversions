# Check which copy of Quanser's libraries Python is using (not a lab)
#
# Run this from VS Code with the Quanser_python_conversions folder open.
# Every line should point inside Quanser_python_conversions\0_libraries\python.
# If a line points to C:\Quanser instead, open a new terminal (the library
# path is only set for terminals opened after the folder was opened).

import pal
import hal
import pal.products.qarm
import pal.utilities.scope
import hal.content.qarm

print("pal:                ", pal.__file__)
print("hal:                ", hal.__file__)
print("pal.products.qarm:  ", pal.products.qarm.__file__)
print("pal.utilities.scope:", pal.utilities.scope.__file__)
print("hal.content.qarm:   ", hal.content.qarm.__file__)

# Our QArm has the extra PWM and current methods
from pal.products.qarm import QArm
print()
print("QArm has read_write_pwm:    ", hasattr(QArm, "read_write_pwm"))
print("QArm has read_write_current:", hasattr(QArm, "read_write_current"))
