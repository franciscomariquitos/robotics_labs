# Próxima sessão: medir o tempo nativo no simulador

O ensaio de 10/11/2026 carregou a fila completa e iniciou movimento em Sim.
Parou pelo limite de captura: após cerca de 26 s tinha atingido 11,42 s da
referência de 25 s, com 126 comandos ainda em cache. Este registo é parcial.
Não estabelece a duração completa nem a causa do atraso. `source_time_s`
descreve a referência; não é enviado como instante de chegada ao controlador.

O relatório offline local está em `verification/studio_timeout_20261110/`:
`summary.json`, `samples.csv`, `timing.png` e `recovered.partial.json`.
Conserva todos os timestamps no CSV; o JSON recuperado contém apenas medições
com tempo crescente e está explicitamente impedido de servir como revisão.

## Alterações preparadas offline

- Captura e execução usam `time.perf_counter`: neste CPython 3.12/Windows,
  `monotonic` usa GetTickCount64 (15,625 ms), enquanto `perf_counter` usa
  QueryPerformanceCounter (resolução indicada de 100 ns). Isto melhora a
  precisão do relógio; não garante frequência de aquisição nem baixa latência.
- Uma falha com amostras recolhidas guarda também `<nome>.partial.json`, depois
  de pedir a paragem. Não sobrescreve ficheiros de evidência.
- `record-studio --diagnostic --capture-timeout-s 90` permite medir a duração
  real em Sim durante mais tempo. Produz um registo de diagnóstico, sem aprovação.
  O limite é explícito e limitado a 180 s; não existe esta opção em `run`.
- A captura normal mantém os limites de aceitação anteriores. Diagnósticos e
  parciais têm fontes distintas que `load_review` rejeita.

## Na bancada, com nova ligação

Abrir PowerShell em `entrega`. Seguir primeiro o [guia da bancada](GUIDE.md)
para rever rede, configuração medida e montagem da sessão. Criar nomes novos:

```powershell
$ipRobo = Read-Host 'IP confirmado do controlador'
$sessao = Get-Date -Format 'yyyyMMdd-HHmmss-fff'
$logs = ".\results\physical\$sessao"
New-Item -ItemType Directory -Path $logs | Out-Null
$config = '.\config\fast_session_config.local.json'
```

Selecionar **Sim** no Studio e confirmar por diagnóstico que
`simulation_robot: true`. Preparar apenas o simulador na pose inicial, em graus:

```text
J1=11.459373, J2=13.184262, J3=28.459724, J4=0, J5=-35, J6=0
```

Preparar standby simulado; a opção de recuperação é explícita e recusa Real,
falhas, filas pendentes e modos incompatíveis:

```powershell
..\.venv\Scripts\python.exe .\scripts\studio_standby.py --prepare --recover-stop --output "$logs\standby.jsonl"
```

Só depois de saída zero, modo 0, estado 2, pose inicial e Sim confirmados,
executar **uma captura de diagnóstico**:

```powershell
.\lab.cmd robot record-studio --config $config --ip $ipRobo --connect --execute --duration 25 --max-total-s 45 --diagnostic --capture-timeout-s 90 --output "$logs\studio-timing-diagnostic.json"
```

Escrever `SIMULATE <serial>` quando pedido. A preparação mantém a espera inicial
de 12 s, separada do movimento e da janela de diagnóstico. O movimento pode
demorar até ao limite de 90 s; esse número não é uma previsão de conclusão.
Mesmo uma captura de diagnóstico completa não aprova movimento físico.

Se houver timeout, guardar `.partial.json` e `.jsonl`. Não repetir a partir de
uma pose intermédia sem preparar novamente o simulador e usar outros nomes.

## Análise offline posterior

O plano fornecido deve corresponder ao hash de comandos do ensaio. Para o
plano local atual de 25 s e limite articular de 0,64 rad/s:

```powershell
..\.venv\Scripts\python.exe .\scripts\analyze_studio_capture.py --record "$logs\studio-timing-diagnostic.jsonl" --plan .\verification\queue-admission-plan.local.json --output "$logs\timing-analysis"
```

Inspecionar duração, avanço na referência, velocidades, paragens, gaps e
configuração/reduced-mode lida na sessão. Só com uma captura completa é possível
ajustar o plano de comandos com base na dinâmica observada e voltar a executar
uma captura normal. Não aumentar limites do controlador nem promover o
diagnóstico a revisão para contornar a rejeição atual.
