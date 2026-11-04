# Laboratory quick start — 5 November 2026

**Native Windows PowerShell. No physical tests have been performed.** Instructor approval is required for enabling and every movement. [Full guide](PHYSICAL_LAB_GUIDE.md) covers configuration, approach and recovery.

1. **Open VS Code at** `C:\Users\fmari\OneDrive\Desktop\ist\rob\robotics_labs`.

```powershell
. .\lab2\.venv\Scripts\Activate.ps1
python .\lab2\prepare_lab.py --render
$stamp = Get-Date -Format 'yyyyMMdd-HHmmss'
$cfg = '.\lab2\session_config.local.json'
```

Activation blocked? Replace `python` with `& .\lab2\.venv\Scripts\python.exe`. Missing dependencies? Run `powershell -ExecutionPolicy Bypass -File .\lab2\setup_lab.ps1`. Do not switch to WSL.

2. **Instructor confirms power/mounting/E-stop, Ethernet, serial and IP.** Configure the assigned laptop address/subnet in Windows Ethernet settings; never guess the robot IP.

```powershell
$env:LITE6_IP = Read-Host 'Instructor-confirmed robot IP'
Get-NetIPConfiguration
Test-NetConnection $env:LITE6_IP -Port 502
python .\lab2\robot_lab.py diagnose --connect --ip $env:LITE6_IP --output ".\lab2\results\physical\$stamp-diagnostic.jsonl"
```

This first test reads angles, TCP, versions, state/mode and faults, then disconnects. It does not enable or move.

3. **Complete measured configuration and checklist** in the [full guide](PHYSICAL_LAB_GUIDE.md#3-measure-and-review-configuration). Copy once, then edit:

```powershell
Copy-Item .\lab2\session_config.template.json $cfg
$start = (Read-Host 'Six measured joint angles in degrees').Split(' ', [System.StringSplitOptions]::RemoveEmptyEntries)
$delta = (Read-Host 'Six approved increments in degrees; initially one nonzero').Split(' ', [System.StringSplitOptions]::RemoveEmptyEntries)
python .\lab2\robot_lab.py jog --config $cfg --start-deg $start --delta-deg $delta --output ".\lab2\results\physical\$stamp-jog-plan.json"
```

After instructor approval, mode 0/state 2, approved reduced settings and clear envelope:

```powershell
python .\lab2\robot_lab.py jog --config $cfg --start-deg $start --delta-deg $delta --connect --execute --enable --output ".\lab2\results\physical\$stamp-jog.jsonl"
```

Type `MOVE <connected serial>` only after checking the displayed motion. The upper software bound is 1 degree; the instructor chooses a suitable smaller displacement/direction. No assumed home, automatic return or restart. Each movement ends in software stop; instructor reviews recovery before another test.

4. **Task 4, stationary and read-only** after frame/identity verification:

```powershell
python .\lab2\robot_lab.py ik --connect --config $cfg --output ".\lab2\results\physical\$stamp-ik.json"
python .\lab2\robot_lab.py analyze-ik --record ".\lab2\results\physical\$stamp-ik.json" --output ".\lab2\results\physical\$stamp-ik-analysis"
$ik = ".\lab2\results\physical\$stamp-ik.json"
```

5. **Swing:** first dry-run, then separately approved approach and segment:

```powershell
python .\lab2\run_lab.py dry-run
python .\lab2\robot_lab.py swing --record $ik --config $cfg --end-s 2 --output ".\lab2\results\physical\$stamp-swing-plan.json"
python .\lab2\robot_lab.py preflight --record $ik --config $cfg --end-s 2 --connect --output ".\lab2\results\physical\$stamp-preflight.jsonl"
python .\lab2\robot_lab.py swing --record $ik --config $cfg --end-s 2 --connect --execute --output ".\lab2\results\physical\$stamp-segment.jsonl"
```

Inspect before additional segments. Change start/end times only after path review. A complete rehearsal omits `--end-s`; it stops at waypoints and does not preserve swing timing. **Timed servo execution remains disabled.**

6. **Stop and retain results.** Physical E-stop is primary. Ctrl+C attempts software stop and disconnect; never depend on Ethernet loss to stop. Do not clear/re-enable after a fault without the instructor.

```powershell
python .\lab2\robot_lab.py export-log --record ".\lab2\results\physical\$stamp-segment.jsonl" --output ".\lab2\results\physical\$stamp-segment.csv"
```

Use a fresh `$stamp` for each new experiment. Keep original logs/configuration; IK analysis supplies CSV/JSON/PNG. Connection failure: check cable/IP/subnet/ports. Start/TCP/clearance error: stop and review, never bypass. State 3/4/5 or nonzero SDK code: instructor recovery. Existing filename: choose a new one.
