# Recuperação do código histórico

Os ZIPs foram verificados por SHA-256 antes de retirar os ficheiros soltos.

- [Research: ZIP](../../.preservation/research-20261112.local.zip), com 65 ficheiros Python, e [inventário](../../.preservation/research-20261112.local.manifest.json).
- [Guias e ferramentas: ZIP](../../.preservation/entrega-archive-workflow-before-20261112-20261112.local.zip), com 26 ficheiros Python, e [inventário](../../.preservation/entrega-archive-workflow-before-20261112-20261112.local.manifest.json).
- [Ferramentas de limpeza já usadas: ZIP](../../.preservation/cleanup-tools-20261112.local.zip), com 2 ficheiros Python.

Total: **93 ficheiros Python históricos retirados das pastas ativas**.
Os backups locais estão excluídos do Git; preservam também ficheiros não commitados.
Não os apagar se forem necessários os dados históricos.

Para recuperar research, na raiz `lab2`:

```powershell
Expand-Archive -LiteralPath .\.preservation\research-20261112.local.zip -DestinationPath .
```

O junction `.venv` foi omitido: o ambiente partilhado original continua em `lab2/.venv`.
Os outros ZIPs conservam os caminhos originais dentro do arquivo. Restaurar ferramentas
para a localização de origem antes de as executar. O código de execução, testes,
modelos necessários e capturas dos ensaios permanecem disponíveis em `entrega`.
