# Investigação e histórico

O trabalho atual começa em [entrega/README.md](../entrega/README.md).

| Pasta | Conteúdo |
| --- | --- |
| `tools/` | Afinação, auditoria, renderização e opções experimentais, incluindo servo Linux |
| `trajectories/` | Pacotes anteriores, variantes rejeitadas e outras geometrias |
| `results/` | Capturas, diagnósticos e comparações anteriores |
| `config/` | Configurações antigas; não usar como configuração atual |
| `docs/` | Guias anteriores e notas de investigação |
| `archives/` | ZIPs da investigação antiga com manifestos de integridade |
| `organization-moves.json` | Correspondência entre caminhos anteriores e atuais |

A única trajetória ativa está em `../entrega/trajectories/selected/`. A configuração operacional anterior está em `archive/previous-operational-profile/`, apenas para consulta histórica. Os vídeos, gráficos e resultados selecionados ficam em `../entrega/results/` para o relatório.

A evidência foi movida sem alterar o conteúdo. Caminhos escritos nas capturas e manifestos descrevem a execução original; não os editar para aparentar uma nova validação.

As ferramentas Python partilham `lite6lab` de `entrega`. Podem ser importadas como `scripts.<nome>` a partir dessa pasta para manter as regressões. Algumas receitas históricas ainda usam caminhos anteriores e precisam de adaptação antes de voltar a correr. Este histórico não é uma fila pronta para o robô. Os scripts de afinação não são usados por `executar.ps1`.

Os ZIPs preservam a antiga árvore de investigação e scripts descontinuados. Extrair apenas para consulta ou reprodução histórica isolada.

## Git archive

Historical run directories under `results/` and `trajectories/` remain local. Their source snapshots and small metadata files are compressed in `history/experimental-records.zip`, with SHA-256 hashes. Full historical captures, redundant rendered media and large binary arrays are not republished; they remain in the local research folders and previous Git history where originally tracked. The previous tracked research source is preserved in `history/tracked-research-before-cleanup.zip`; active media and evidence for the report remain under `../entrega/`.

The former geometric construction records and original loader are in `archive/geometric-construction/`. They are historical evidence, not runtime dependencies. The selected package includes its own geometric parameters and integrity manifest.
