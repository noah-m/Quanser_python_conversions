# Quanser QArm labs: Simulink to Python

Python versions of Quanser's QArm robotics labs (Quanser Academic Resources,
`6_teaching/3_Robotics`), made by UBC co-op students for Quanser.
Started by Evan Li (fall 2026), continued by Noah Mould. Quanser contact: John Pineros.

## What Quanser asked for

For each lesson, in both a digital twin (Quanser Interactive Labs) and a hardware version:

- **Python scripts**, an instructor version (complete) and a student version
  (sections left blank for students to complete). Student files end in `_student`.
- **Lab procedures as Word files** (not PDFs; Quanser makes the PDFs), built from
  `templates/Quanser Lab Procedure Template.docx`, again as instructor and student versions.
- Keep it simple. Use Quanser's QArm Mini Python labs
  (`sp3_pick_and_place/.../hardware/python`) as the style guide. Only add a GUI when a lab
  really needs one.

Order agreed with John (Nov 9, 2026): sp4 Kinematic Manipulation (L1 to L5), then sp5
Velocity Manipulation, then sp6 Visual Manipulation if time allows. No deadline.

## Layout

This repo copies the folder layout of Quanser's own repo, so the folders can be dropped
straight into it.

```
0_libraries/python/        Quanser's hal and pal libraries, with our changes
6_teaching/3_Robotics/     the lessons; each has digital_twin/python and hardware/python
templates/                 Quanser's Python and Word templates (not delivered)
dev_tests/                 our test scripts (not delivered)
```

## Changes to Quanser's libraries

Only the library files the QArm labs use are kept (10 of Quanser's 40); the files for
other products were removed. If a later lab needs another file (for example
`hal/utilities/image_processing.py` for sp6), copy it in from Quanser's repo unchanged,
in its own commit, before editing it.

The first library commit (`f7a7c8a`) is an untouched copy of Quanser's `hal` and `pal`
(dev-windows, Dec 2, 2026 release). To see what we changed in the files we kept, run:

```
git diff --diff-filter=M f7a7c8a -- 0_libraries
```

(`--diff-filter=M` shows modified files only, hiding the removed ones.)

- `pal/products/qarm.py`: `QArm` takes a `jointMode` argument (0 position, 1 PWM,
  254 current; one number for all joints or a list of four), and has `read_write_pwm()`
  and `read_write_current()`. Stock behaviour is unchanged when `jointMode` is left out.
- `pal/utilities/scope.py`: faster live plots. Each signal keeps one curve that is
  updated in place, instead of adding a new plot item for every chunk (the stock scope
  slows to a crawl after about 5 s). `processEvents()` is skipped inside a running Qt
  event loop.
- `hal/content/qarm.py` (new): QArm version of `hal/content/qarm_mini.py`, with
  `QArmKeyboardNavigator`, `DataIO` and `PlotData`.

Known issue left for Quanser: `QArmKeyboardNavigator` in `hal/products/qarm.py` was copied
from the QArm Mini and crashes with the QArm (wrong number of values unpacked from the
kinematics functions, and it reads keys the way QKeyboard doesn't). Use the one in
`hal/content/qarm.py`.

## Testing on a lab laptop

1. Clone this repo somewhere outside `C:\QArmLab`, and check out the branch you want.
2. Open the `Quanser_python_conversions` folder itself in VS Code (not a parent folder).
3. Open a **new** terminal and run `dev_tests/check_libraries.py`. Every path should point
   inside this repo's `0_libraries/python`. `.vscode/settings.json` sets this up; it only
   applies to terminals opened after the folder was opened.
4. Run a lab script with the Run button. For the digital twin, open Quanser Interactive
   Labs and load the QArm workspace first.

Scripts run anywhere else use the stock libraries in `C:\Quanser`.

## Status

| Lesson | Python | Lab procedures |
| --- | --- | --- |
| sp0 Play | Evan's versions, GUI style; run, not yet restyled | Evan's student versions |
| sp4 L1 Low Level Control | Evan's versions, GUI style; Part 3 (wrist current) unfinished | Not written |
| sp4 L2 Workspace Identification | In progress | In progress |
| sp4 L3 to L5, sp5, sp6 | Not started | Not started |

## Delivering to Quanser

John shares a OneDrive folder (`John Pineros - UBC_Files`). Copy finished files into it
using this same folder layout, Word files rather than PDFs.
