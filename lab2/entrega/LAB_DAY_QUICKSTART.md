# Atualização para 12/11/2026

Usar [ENSAIO_20261112.md](ENSAIO_20261112.md): opções Windows/fila e Linux
PREEMPT_RT/servo, perfil compatível de **16,04 s** e perfil rápido condicional
de **7,67 s / 48,60 cm/s**. Ambos têm aceleração positiva efetiva no downswing
da dinâmica. O perfil rápido exige limites articulares superiores aos da
configuração guardada; o servo físico ainda não está comissionado.

Verificação rápida, sem ligação ao robô, IK ou dinâmica, dentro de `entrega`:
`.\scripts\check_lab_ready.cmd --output results\lab_day\offline.json`.

O restante conteúdo descreve percursos anteriores. Os comandos físicos atuais
e condições de aprovação estão no guia acima.

---

# Dia de laboratório — sequência essencial

**Revisão da fluidez:** seguir [o guia de 12/11/2026](ENSAIO_20261112.md).
O candidato contínuo mais recente dura **12,70 s**, com **37,96 cm/s** de TCP
na simulação dinâmica. O ensaio servo Docker e os seus picos estão documentados;
a repetição com a barreira temporal atual abortou por atraso. A execução física
servo continua por qualificar. Os perfis de 34,24 s e a sequência de 265 comandos
abaixo são históricos e exigem revisões próprias.

Executar em **Windows PowerShell dentro de `entrega`**. A execução física definitiva
do swing selecionado continua pendente. Não reutilizar evidência de `high_open`.
Levar este guia e o [procedimento completo](docs/physical_lab/GUIDE.md).

**Preparação local reutilizável:** o [fluxo Docker](docs/DOCKER_STUDIO.md)
automatiza arranque, pose virtual, IK, swing e gráficos. Não é necessário repetir
MuJoCo ou toda a suíte de testes em cada sessão quando código/modelo/perfil não
mudaram. A captura Docker de 11/11/2026 completou o swing, mas durou 64,31 s para
uma referência de 25 s e **não passou a revisão para execução física**.
É necessária uma revisão válida do controlador atribuído, além das verificações
atuais da bancada; o ficheiro Docker não substitui essa revisão.

1. **Antes de sair**, sem robô, verificar a integridade da evidência já aprovada:

   ```powershell
   $py = '.\.venv\Scripts\python.exe'
   if (Test-Path '..\.venv\Scripts\python.exe') { $py = '..\.venv\Scripts\python.exe' }
   & $py golf.py simulate --verify-only
   & $py scripts\verify_outputs.py
   ```

   Exigir códigos de saída zero e `passed: true`. Estes comandos verificam dados
   guardados, sem repetir a dinâmica. `hardware_ready: false` é esperado.
   Depois de alterações ao código/modelo/perfil, executar também `golf.py check
   --tests` e a validação afetada. Preview e nova aquisição Docker são opcionais
   para uma revisão inalterada. Os pedidos de IK offline não são medições.

2. **Na bancada**, confirmar acesso exclusivo, montagem, garra original aberta
   e vazia, cabos, área livre, docente, E-stop e Ethernet. Usar os valores de
   IP/rede da bancada. Criar nomes novos para esta tentativa:

   ```powershell
   $py = '.\.venv\Scripts\python.exe'
   if (Test-Path '..\.venv\Scripts\python.exe') { $py = '..\.venv\Scripts\python.exe' }
   $ipRobo = Read-Host 'IP confirmado do controlador'
   $sessao = Get-Date -Format 'yyyyMMdd-HHmmss-fff'
   $logs = Join-Path '.\results\physical' $sessao
   New-Item -ItemType Directory -Path $logs | Out-Null
   $config = '.\config\fast_session_config.local.json'
   $configIK = '.\config\session_config.local.json'
   $revisao = Join-Path $logs 'studio-review.json'
   & $py golf.py robot diagnose --connect --ip $ipRobo --output "$logs\diagnostic.jsonl"
   ```

3. **Rever configurações medidas**, usando os templates se necessário. Confirmar
   serial, firmware completo, SDK 1.18.4, TCP ativo, mundo/base, carga/CoG e
   limites. Zero de payload pode estar correto. O ponto virtual do modelo está
   81,1 mm à frente da flange; o TCP ativo anteriormente observado era zero.
   Tratar estes dois referenciais explicitamente; ver
   [calibração](docs/physical_lab/CALIBRATION.md). Só marcar verificações feitas
   hoje. Nunca alterar offsets/carga ou limpar falhas por tentativa e erro.

4. **Task 4 atual, apenas leitura**, com o braço parado e a configuração IK
   validada (distinta do perfil rápido):

   ```powershell
   $py = '.\.venv\Scripts\python.exe'
   if (Test-Path '..\.venv\Scripts\python.exe') { $py = '..\.venv\Scripts\python.exe' }
   & $py golf.py ik --connect --config $configIK --output "$logs\current-ik.json"
   & $py golf.py ik --record "$logs\current-ik.json" --output "$logs\ik-analysis"
   ```

   Inspecionar falhas, índices em falta, mudanças de ramo e erros DH do TCP
   ativo e do ponto virtual. Isto não autoriza movimento.

5. **Commissioning lento supervisionado**: rever primeiro uma pequena amplitude
   no Studio sob controlo do docente, ao ritmo autorizado. A aproximação completa
   deve ser revista separadamente. A fila de 25 s só avança depois dos passos
   seguintes; a revisão de uma fila lenta não valida outra duração.

6. **Studio — Simulate Robot no mesmo controlador**, pronto em mode 0, feedback
   state 2, fila vazia, sem falhas, já na pose inicial do swing em graus:
   `[11.459373, 13.184262, 28.459724, 0, -35, 0]`. O braço físico deve permanecer
   imóvel. A preparação da pose simulada é manual.

   ```powershell
   $py = '.\.venv\Scripts\python.exe'
   if (Test-Path '..\.venv\Scripts\python.exe') { $py = '..\.venv\Scripts\python.exe' }
   & $py golf.py robot diagnose --config $config --ip $ipRobo --connect --output "$logs\studio-diagnostic.jsonl"
   & $py golf.py robot record-studio --config $config --ip $ipRobo --connect --execute --duration 25 --max-total-s 45 --output $revisao
   ```

   Escrever `SIMULATE <serial>` só após confirmar o modo. Exigir saída zero e
   `native_review_passed` no JSONL. A existência do JSON isolado não basta.

7. **Real Robot, preflight sem movimento**: docente prepara modo/estado,
   motores, reduced mode e bancada. Ler a pose real e rever a aproximação:

   ```powershell
   $py = '.\.venv\Scripts\python.exe'
   if (Test-Path '..\.venv\Scripts\python.exe') { $py = '..\.venv\Scripts\python.exe' }
   & $py golf.py robot diagnose --config $config --ip $ipRobo --connect --output "$logs\real-diagnostic.jsonl"
   & $py golf.py robot preflight --config $config --ip $ipRobo --connect --review $revisao --duration 25 --max-total-s 45 --output "$logs\preflight.jsonl"
   ```

   Exigir `passed`, `native_geometry_verified` e `execution_ready` verdadeiros.
   Pose/configuração alterada exige novo plano; fila/limites alterados exigem
   nova revisão Studio. Verificar as margens reais com o docente.

8. **Ensaio expressamente autorizado**, área livre, E-stop acessível, gravação
   de vídeo já iniciada (braço/garra/cena completos, identificação da tentativa):

   ```powershell
   $py = '.\.venv\Scripts\python.exe'
   if (Test-Path '..\.venv\Scripts\python.exe') { $py = '..\.venv\Scripts\python.exe' }
   & $py golf.py robot run --config $config --ip $ipRobo --connect --execute --review $revisao --duration 25 --max-total-s 45 --output "$logs\execution.jsonl"
   ```

   Só escrever `MOVE <serial>` depois de rever os alvos. O programa aproxima,
   carrega a fila parada e retoma uma vez. Não regressa automaticamente ao início.

9. **Aceitar e guardar**: código zero, `completed_continuous_swing` e aceitação
   de fluidez verdadeira. Gerar comparação offline e associar vídeo/configuração:

   ```powershell
   $py = '.\.venv\Scripts\python.exe'
   if (Test-Path '..\.venv\Scripts\python.exe') { $py = '..\.venv\Scripts\python.exe' }
   Select-String -LiteralPath "$logs\execution.jsonl" -Pattern 'completed_continuous_swing|fluidity_acceptance'
   & $py golf.py robot analyze --record "$logs\execution.jsonl" --output "$logs\comparison"
   & $py golf.py robot export-log --record "$logs\execution.jsonl" --output "$logs\execution.csv"
   ```

Qualquer rejeição: parar a tentativa, guardar logs e consultar
[recuperação](docs/physical_lab/GUIDE.md#failure-recovery). Perigo ou perda de
controlo: usar o E-stop físico. Não contornar checks nem repetir automaticamente.
