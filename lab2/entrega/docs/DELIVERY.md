# Academic delivery and preservation audit

## Organização atual

A versão académica está em `lab2/entrega/` e a versão completa está em
`lab2/research/`, ao mesmo nível. A pasta temporária de worktree foi retirada
depois de todos os seus ficheiros serem transferidos. Não existe uma versão
de trabalho escondida dentro da outra.

As configurações passaram para `config/`. O antigo adaptador académico foi
separado em `lite6lab/cli/tasks.py`, `lite6lab/analysis/current_swing.py` e
`lite6lab/io.py`. Usa-se o `.venv` comum da raiz; um pacote autónomo também
pode instalar o seu próprio ambiente.

Foram acrescentados comentários/docstrings em português a todo o Python próprio,
incluindo scripts e testes. O código de terceiros não foi alterado. Os hashes
dos fontes comentados foram atualizados no manifesto sem desativar a verificação
de integridade. Os parâmetros, arrays e mídia aprovados não foram regravados.
Consulte [CODIGO.md](CODIGO.md) para navegar e
[a validação desta organização](../experiments/simulation/organization-validation.json)
para os resultados atuais. Os JSON de auditoria anteriores são snapshots da
primeira entrega, não uma listagem de caminhos atual.

O ZIP inicialmente entregue é uma fotografia anterior à reorganização. A pasta
`entrega` é agora a fonte da versão académica atual.

## Preservação anterior à reorganização

The complete development snapshot is preserved on `lab2/full-research` at
`64d7d7463237194a6310bce8ba1b65cb877db1b8`. The original academic snapshot is
`lab2/academic-submission` at `2fb5f284ead69e26a6c8171e71bd309c631f01da`.
These commits predate the current folder layout and comments. The main checkout
now contains the requested organization; its index and Lab 1 were preserved.
No push or robot operation was performed.

The academic simplification changes the public interface and the material shown
to the professor. It deliberately retains the verified numerical engine and
the original regression suite. The layered swing classes are required to
reconstruct the exact chosen motion; the historical classes support exact
baseline/analysis regressions. Reducing their file count would add unnecessary
behavioural risk. The package is substantially smaller by excluding the obsolete
11.7 MB historical report bundle and keeping only 263 kB of exact regression
inputs. The before/after file and byte totals are in [submission_audit.json](submission_audit.json).

Preserved behaviour includes nominal standard-DH FK, independent XML-chain FK,
the exact selected joint and Cartesian trajectory and derivatives/time law,
all selected parameters, pinned 500 Hz MuJoCo dynamics and collision policy,
joint/velocity/acceleration/clearance checks, native SDK command queue and audited
approach, operator confirmation, identity/frame/payload/reduced-mode checks,
fault/queue/tracking/time/fluidity handling, and independent-DH IK analysis.
The active-TCP mapping and current-swing IK-request interface add needed access
to the existing analyzer without changing the selected trajectory.

The complete original suite and independent original/academic comparisons were
run offline. Exact results are in [equivalence.json](../experiments/simulation/equivalence.json)
and [validation.json](../experiments/simulation/validation.json). Source/model
hashes were identical for that first comparison; the current comments change
source hashes only. Saved NPZ arrays, video and GIF remain identical. There are zero measured
cross-version differences for the compared arrays and SDK-plan dictionaries.

In that initial academic snapshot, two top-level tracked files were excluded: `report.zip`
and its checksum. Their recoverable copies remain in the preservation area,
the complete research branch and the original source ZIP. The
[historical member audit](historical_artifact_audit.json) accounts for all 40
members of that report. Existing laboratory guides were retained; new
[quickstart](../LAB_DAY_QUICKSTART.md) and [detailed guide](physical_lab/GUIDE.md)
provide one current sequence from the lab directory. Other edits are adapters,
documentation, packaging configuration or generated task/report outputs.

The local private preservation archive contains measured configurations, raw
physical logs, original/reference video/course material and old verification
outputs with checksums. These remain excluded from Git and the submission ZIP.
Recovery instructions and the complete tracked/untracked/ignored inventory are
stored in the private `.preservation/` directory of the original checkout.

The final ZIP contains only public academic source, tests, docs, selected
evidence, current report and the 31 pinned model files with upstream licence.
It excludes `.venv`, caches, Git metadata, private configs, raw physical logs and
unnecessary experimental outputs. A per-file SHA-256 manifest and external ZIP
checksum make the handoff checkable. Model data is shared locally by hard links
during preparation; the ZIP contains ordinary files.

Limitations remain explicit: current-swing manufacturer IK and a genuine native
review are pending; a final supervised physical swing with feedback/video has
not been performed; finite nominal clearance does not prove physical clearance;
controller timing can differ from the mathematical reference; and host telemetry
is not external metrology or an independent safety watchdog. The legacy tiny-jog
executor only supports its commissioned 81.1 mm active TCP; zero-TCP hardware
requires supervised manual commissioning or separately qualified support.

`report/academic.pdf` is a generated six-page portable report. The editable
LaTeX source was checked for file references and equations but was not compiled
because no LaTeX toolchain is installed. No fresh-machine package installation
or physical controller compatibility is claimed. Offline command checks used
the existing validated Windows/Python 3.12 environment.
