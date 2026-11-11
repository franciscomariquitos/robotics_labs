# IST Robotics Lab 2 — Lite 6 golf swing

Esta é a versão de **entrega académica**, independente da pasta `research`.
Para o candidato rápido preparado para o próximo ensaio, consultar
[o guia de 12/11/2026](ENSAIO_20261112.md): 65 comandos, 28,54 s no Docker,
qualificação dinâmica no controlador da bancada ainda pendente.
Comece pelo relatório e pelos quatro comandos abaixo. Para navegar no código,
consulte [o guia comentado](docs/CODIGO.md); as configurações estão agrupadas
em [config/](config/README.md).

Four tasks: independent standard-DH forward kinematics; a six-axis swing and
MuJoCo validation; guarded SDK execution; built-in controller IK evaluated by
independent FK. The verified trajectory is `outward_bent_20261106`.

![Selected swing — simulation](approved/swing.gif)

The simulation lasts **11.85 s**, with **0.253 mm** maximum model TCP tracking
error, **8.180 mm** minimum sampled nominal clearance and **zero forbidden
contacts**. The controller reference is stretched to **25 s**. Native Studio
review on the laboratory controller, physical current-swing IK and the definitive
physical swing remain pending. The local Docker controller has now completed
the swing and 210 actual SDK IK queries; see [Docker results and automation](docs/DOCKER_STUDIO.md).
The stock gripper is open and empty; the ball is virtual.

Para repetir o fluxo Docker automaticamente, dentro de `entrega`:

```powershell
$py = '.\.venv\Scripts\python.exe'
if (Test-Path '..\.venv\Scripts\python.exe') { $py = '..\.venv\Scripts\python.exe' }
& $py scripts\docker_studio.py all --execute --open-studio
```

Este comando inicia o contentor existente, avalia IK, prepara a pose virtual,
executa a fila e gera gráficos. Reutiliza a evidência MuJoCo aprovada, sem repetir
a dinâmica. Os resultados Docker nunca autorizam movimento físico.

Use CPython **3.12**, Windows PowerShell, and open **the `entrega` directory**:

```powershell
powershell -ExecutionPolicy Bypass -File .\setup_lab.ps1
$py = '.\.venv\Scripts\python.exe'
if (Test-Path '..\.venv\Scripts\python.exe') { $py = '..\.venv\Scripts\python.exe' }
& $py golf.py fk
& $py golf.py simulate
& $py golf.py ik
& $py golf.py robot
& $py golf.py check --tests
```

All four task defaults are offline and non-moving. `ik` prepares current-swing
pose requests; `robot` defaults to a diagnostic dry-run. JSON outputs go to new
files under `verification/`. `simulate` repeats the original 500 Hz dynamics
and checks every saved array; use `--verify-only` for a faster evidence check.
Setup downloads the checksum-pinned model only if it is missing.

| Task | Read first | Implementation |
| --- | --- | --- |
| 1 — FK | [Report PDF](report/academic.pdf), [LaTeX](report/main.tex) | `lite6lab/core/kinematics.py` |
| 2 — swing | [Metrics](approved/simulation_metrics.json), [video](approved/swing.mp4) | `lite6lab/swing/`, `lite6lab/simulation/` |
| 3 — SDK | [Lab-day quickstart](LAB_DAY_QUICKSTART.md), [full guide](docs/physical_lab/GUIDE.md) | `lite6lab/robot/` |
| 4 — IK | [Current-swing IK procedure](docs/physical_lab/GUIDE.md#task-4-current-swing-ik) | `lite6lab/analysis/task4.py` |

The public task interface is `golf.py`. The adapter in
`lite6lab/cli/tasks.py` delegates to the verified implementation; current-swing
IK belongs to `lite6lab/analysis/current_swing.py` and JSON persistence to
`lite6lab/io.py`. The layered
curve builder is retained because its composition defines the selected motion;
it has not been replaced by sparse interpolation. Existing
`check/preview/diagnose/plan/record-studio/run` commands remain compatible.

[Regression and equivalence](docs/VERIFICATION.md) records measured differences
from `lab2/full-research`. [Provenance](docs/PROVENANCE.md) explains the compact
historical data. Previous physical results in
[experiments/physical_preliminary](experiments/physical_preliminary/README.md)
belong to the earlier `high_open` trajectory. No current physical success is
claimed; [physical_final](experiments/physical_final/README.md) lists what is
still required. The [original detailed guide](START_HERE.md) and SDK reviews
remain available for exceptional cases (todos os comandos locais partem agora de `entrega`).
