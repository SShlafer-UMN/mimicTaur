# Taurus URDF check kit

## One-time setup

You need Python 3.11 (3.12 or 3.13 should also work). In PowerShell, from this folder:

```powershell
cd "C:\path\to\Taurus_URDF_Check"
py -3.11 -m venv .venv
.venv\Scripts\activate
pip install -r requirements.txt
```

If `py` isn't recognised, use `python -m venv .venv` instead.
If activation is blocked ("running scripts is disabled"), run this once and try again:

```powershell
Set-ExecutionPolicy -Scope CurrentUser RemoteSigned
```

## Every time you open a new PowerShell window

```powershell
cd "C:\path\to\Taurus_URDF_Check"
.venv\Scripts\activate
```

## Commands

Point each command at your export folder (the one the exporter creates, with `urdf`, `meshes` and `package.xml` inside). Keep the quotes if the path has spaces.

**1. Check the export** (start here)

```powershell
python check_export.py "C:\path\to\your\export"
```

Prints a report and ends with `RESULT: PASS` or `RESULT: FAIL`. The report is saved to `results\check_report.txt`, which is handy to send to the team.

**2. See the robot exactly as the URDF describes it**

```powershell
python view_export.py "C:\path\to\your\export"
python view_export.py "C:\path\to\your\export" --q qL2=30 qR4=-45
```

Opens a 3D view in your browser (drag to rotate, scroll to zoom) and saves it with a PNG in `results`. The second line shows the robot with some joints moved (degrees). This one doesn't use the Corke toolbox.

**3. Move the joints yourself with sliders**

```powershell
python sliders.py "C:\path\to\your\export"
python sliders.py "C:\path\to\your\export" --arm left
```

Opens the Corke toolbox's viewer in your browser with one slider per joint and live gripper positions. Press `Ctrl+C` in PowerShell to stop.

**4. Watch every joint move through its range**

```powershell
python sweep.py "C:\path\to\your\export"
python sweep.py "C:\path\to\your\export" --arm left --record sweep
```

Each joint goes to its lower limit, its upper limit and back. `--record sweep` also saves a video. Press `Ctrl+C` to close at the end.

If Windows Firewall asks about Python for the viewer, allow it on private networks. It only talks to your own PC.


