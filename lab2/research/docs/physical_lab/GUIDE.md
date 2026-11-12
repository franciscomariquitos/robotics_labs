# Preparação e ensaio físico do Lite 6

Este guia usa **PowerShell aberto em `entrega`**, CPython 3.12 e SDK 1.18.4.
O swing atual é `outward_bent_20261106`, SHA-256
`6588ae8a252b71aa80da0b95862c31ac9975e1b2f16f583057bcd7aeaaeb3714`.
A execução física definitiva, o IK atual e a revisão nativa dessa fila continuam
pendentes. A sessão de 5/11/2026 foi preliminar e usou outra trajetória.

O [quickstart](../../LAB_DAY_QUICKSTART.md) contém a sequência essencial. O
[guia original](../../START_HERE.md), [revisão SDK](../SDK_EXECUTION.md) e
[protocolo contínuo](../CONTINUOUS_EXECUTION.md) permanecem disponíveis. Os seus
comandos, tal como os deste guia, começam na pasta `entrega`.

## Antes de chegar

Executar `setup_lab.ps1` com Internet antes da sessão. Levar o computador com
`.venv`, os 31 ficheiros verificados em `vendor`, templates/configurações locais,
o ZIP de entrega, vídeo aprovado e estes guias. Não depender de instalar pacotes
ou descarregar modelos no laboratório. Setup é a única etapa que pode precisar
de Internet; os testes não se ligam ao robô.

```powershell
$py = '.\.venv\Scripts\python.exe'
if (Test-Path '..\.venv\Scripts\python.exe') { $py = '..\.venv\Scripts\python.exe' }
& $py golf.py check --tests
& $py scripts\verify_outputs.py --simulate
& $py golf.py fk
& $py golf.py ik
& $py golf.py robot
& $py golf.py preview
```

Os checks exigem saída zero e `passed: true`; `hardware_ready: false` é esperado.
O último comando abre a animação selecionada e deve ser fechado antes da sessão.
`fk` escreve as seis matrizes DH e a transformação final. `ik` escreve pedidos
de poses, sem respostas inventadas. `robot` imprime `connected: false`.
`experiments/simulation/offline-plan.json` contém a fila completa calculada
offline para início no address. A sua aprovação não confirma a pose real.

Para ensaiar o plano completo sem ligação, a partir do address conhecido:

```powershell
$py = '.\.venv\Scripts\python.exe'
if (Test-Path '..\.venv\Scripts\python.exe') { $py = '..\.venv\Scripts\python.exe' }
& $py golf.py robot plan --start-deg 11.459373 13.184262 28.459724 0 -35 0 --duration 25 --max-total-s 45 --output .\verification\labday-dry-plan.json
```

O output é um JSON novo com aproximação, 265 comandos e limites. `passed: true`
refere-se à geometria nominal; `execution_ready: false` permanece até existir
captura nativa aprovada. Um segundo ensaio exige outro nome de output.

Preparar a folha [SESSION_RECORD](SESSION_RECORD.md): identidade, firmware,
versões, montagem, base/mundo, TCP, payload/CoG, juntas atuais, limites, revisão
do docente, gravação de vídeo e hashes dos ficheiros. Os detalhes ficam locais.

## Ligação e bancada

Confirmar que há um único computador e processo a comandar o Lite 6. O Studio
pode observar/configurar sob supervisão, sem executar outro programa de movimento.
Confirmar alimentação, Ethernet e endereço/sub-rede indicados no laboratório.
Não adivinhar IP nem alterar a configuração de rede do controlador.

Confirmar montagem rígida, garra estreita original aberta e vazia, volume livre,
cabos sem risco de enrolamento, obstáculos e margens reais em todo o percurso.
A mesa e bola da simulação são hipóteses; o teste de 8 mm não mede a bancada.
Não existe taco nem impacto modelado. Uma ferramenta diferente exige nova revisão.
O docente deve autorizar os movimentos e explicar a recuperação/E-stop local.

Criar uma sessão nova e fazer diagnóstico só de leitura:

```powershell
$py = '.\.venv\Scripts\python.exe'
if (Test-Path '..\.venv\Scripts\python.exe') { $py = '..\.venv\Scripts\python.exe' }
$ipRobo = Read-Host 'IP confirmado no laboratorio'
$sessao = Get-Date -Format 'yyyyMMdd-HHmmss-fff'
$logs = Join-Path '.\results\physical' $sessao
New-Item -ItemType Directory -Path $logs | Out-Null
$config = '.\config\fast_session_config.local.json'
$configIK = '.\config\session_config.local.json'
$revisao = Join-Path $logs 'studio-review.json'
& $py golf.py robot diagnose --connect --ip $ipRobo --output "$logs\diagnostic.jsonl"
```

O programa lê serial, firmware, juntas, TCP, payload, modo, estado e falhas.
Não ativa motores nem limpa erros/avisos. O SDK é construído desconectado e os
seus clears automáticos estão bloqueados antes de ligar. A proteção depende da
versão inspecionada 1.18.4. Uma leitura falhada pode deixar informação parcial
no JSONL; guardar esse ficheiro.

Confirmar axis=6, device_type=9, serial e firmware completos, `error_code=0`,
`warning_code=0` e `simulation_robot` coerente com a etapa. Guardar as juntas
efetivamente lidas. O estado inicial genérico do Studio não é o address do swing.

## Configuração e frames

Seguir [CALIBRATION](CALIBRATION.md). Criar ficheiros locais a partir dos
templates **apenas se não existirem**:

```powershell
if (-not (Test-Path -LiteralPath $config)) { Copy-Item -LiteralPath '.\config\fast_session_config.template.json' -Destination $config }
if (-not (Test-Path -LiteralPath $configIK)) { Copy-Item -LiteralPath '.\config\session_config.template.json' -Destination $configIK }
notepad $config
notepad $configIK
```

Rever os valores de hoje. O perfil rápido exige base/world coincidentes e world
offset zero. A matriz `T_flange_tcp` regista o TCP ativo, que pode ser zero;
não confundir com o ponto virtual de 81,1 mm. `Payload=0` não é automaticamente
errado. Nenhum script faz calibração ou altera a carga. Todos os booleanos só
passam a true depois da verificação concreta. Uma configuração antiga não serve
de aprovação para a montagem atual.

## Task 4: current-swing IK

Com o braço parado, sem falhas e com semântica IK flange/TCP confirmada, usar o
ficheiro IK medido. O programa gera pelo menos 201 poses distribuídas por todo
o swing atual, incluindo os nós das fases, e faz exclusivamente queries:

```powershell
$py = '.\.venv\Scripts\python.exe'
if (Test-Path '..\.venv\Scripts\python.exe') { $py = '..\.venv\Scripts\python.exe' }
& $py golf.py ik --connect --config $configIK --output "$logs\current-ik.json"
& $py golf.py ik --record "$logs\current-ik.json" --output "$logs\ik-analysis"
```

O primeiro comando não envia trajetórias nem exige `--execute`. Guarda pedidos,
respostas brutas, código SDK, juntas válidas, leitura estacionária, identidade,
timestamps e configuração. Uma falha de transporte guarda o registo parcial.
O segundo comando é offline e cria `analysis.json`, `errors.csv`, `errors.png`
e `selected_tool_analysis.json`. Não repetir para a mesma pasta de saída.

Inspecionar todas as falhas, índices em falta, saltos de ramo (>0,3 rad entre
respostas adjacentes) e erros de posição/orientação. Um código SDK zero não basta
se as juntas forem inválidas. O DH nominal independente reconstrói os resultados.
Com TCP ativo zero, os pedidos são poses da flange correspondentes às mesmas
juntas selecionadas; a pose do ponto virtual é guardada e reconstruída à parte.
Nenhum offset no controlador é modificado. O relatório distingue a discrepância
DH/XML do erro do resolvedor; não atribuir tudo ao IK ou a erro físico absoluto.

Os registos históricos do bundle são `SIMULATION_ONLY`, pertencem a `high_open`
e servem apenas para regressão do software de análise. Não foi encontrado um
dataset genuíno completo de IK ao longo do swing atual. A telemetria preliminar
permite comparar FK, não substituir esta aquisição. O analisador público rejeita
hash, poses, cobertura temporal ou TCP incompatíveis com o swing atual.

## Commissioning lento e aproximação

Antes da fila completa, o docente revê um pequeno movimento lento na bancada,
usando Studio e os limites autorizados. Registar configurações inicial/final,
direção, velocidade, feedback e vídeo. Não há obrigação de usar automaticamente
o executor contínuo para esta primeira verificação.

O caminho de jog protegido é mantido: `golf.py robot jog --help` mostra as opções.
Exige seis juntas iniciais lidas, incremento de uma ou duas juntas <=1 grau,
configuração de commissioning revista, opt-ins e confirmação do serial. Esse
executor legado exige TCP ativo de 81,1 mm; se o TCP medido for zero, ele bloqueia.
Nesse caso usar commissioning manual pelo docente ou qualificar outro adaptador,
sem alterar TCP só para fazer passar o check. Não usar o swing histórico como
se fosse o atual.

A aproximação é planeada separadamente a partir das juntas reais. Os segmentos
da aproximação são parados, lentos e auditados; só depois começa a fila contínua.
O regresso da pose final pode necessitar preparação de J5. Um percurso direto
rejeitado por folga não deve ser forçado. Se nenhuma aproximação passar, parar e
rever com o docente; só reposicionar manualmente depois de analisar a cena.

## Captura nativa Studio

Selecionar manualmente **Simulate Robot**, ligado ao mesmo controlador a usar
no ensaio. A documentação do fabricante diz que o braço físico permanece imóvel,
mas as alterações de configuração ainda se aplicam ao controlador real:
[Studio](https://docs.ufactory.cc/user_manual/ufactoryStudio/4.live_control.html).
Verificar a flag por diagnóstico antes de qualquer comando.

Preparar apenas o braço simulado em mode 0, feedback state 2, fila vazia,
sem falhas, já no address em graus:

```
[11.459373, 13.184262, 28.459724, 0, -35, 0]
```

A preparação simulada é manual e não autoriza essa aproximação no braço real.

```powershell
$py = '.\.venv\Scripts\python.exe'
if (Test-Path '..\.venv\Scripts\python.exe') { $py = '..\.venv\Scripts\python.exe' }
& $py golf.py robot diagnose --config $config --ip $ipRobo --connect --output "$logs\studio-diagnostic.jsonl"
& $py golf.py robot record-studio --config $config --ip $ipRobo --connect --execute --duration 25 --max-total-s 45 --output $revisao
```

Escrever `SIMULATE <serial>` apenas após confirmar a seleção e identidade.
O programa pausa o braço simulado parado, carrega os 265 comandos, verifica a
fila inteira e retoma uma vez. Não seleciona simulação nem ativa motores.
Exigir código zero, `Native review:` e evento `native_review_passed` no JSONL.
O JSON pode existir mesmo que a validação final o rejeite. Uma captura rejeitada
não permite avançar. O braço real deve permanecer imóvel nesta etapa.

## Preflight real e autorização

Selecionar **Real Robot** manualmente. Rever bancada, TCP e payload de novo.
O docente prepara motores, mode 0, feedback state 2, reduced mode e fila vazia.
Estados 3/4/5 ou falhas exigem recuperação manual; o script não os recupera.
As [definições de modo/estado](https://docs.ufactory.cc/user_manual/ufactoryStudio/10.motion_mode_and_state.html)
do fabricante devem ser revistas para o firmware da bancada.

```powershell
$py = '.\.venv\Scripts\python.exe'
if (Test-Path '..\.venv\Scripts\python.exe') { $py = '..\.venv\Scripts\python.exe' }
& $py golf.py robot diagnose --config $config --ip $ipRobo --connect --output "$logs\real-diagnostic.jsonl"
& $py golf.py robot preflight --config $config --ip $ipRobo --connect --review $revisao --duration 25 --max-total-s 45 --output "$logs\preflight.jsonl"
```

Estes comandos não movem. Exigir `passed: true`, `native_geometry_verified: true`
e `execution_ready: true`. O plano ligado valida geometria e revisão da fila;
o `run` faz adicionalmente o preflight completo de hardware antes da confirmação.
`execution_ready` não é uma certificação de segurança física.
Rever os `approach_segments`, rota, alvos, folgas e limites com o docente.
Pose alterada depois do plano exige novo planeamento.

Unidades internas: juntas/velocidades/acelerações em rad, rad/s, rad/s²;
translações em m. SDK: XYZ em mm e orientações/juntas em rad quando indicado;
raio de blending **sempre em mm**. A fila usa `wait=False`, raios intermédios
positivos <=0,5 mm e um alvo final de paragem. Firmware <1.5.20 é rejeitado.
A fila precisa de semântica nativa comprovada, capacidade suficiente e confirmação
de cada comando. Não existe fallback para um swing com paragens intermédias.

A referência de 25 s é uma escala temporal uniforme do swing de 11,85 s.
O controlador impõe a sua interpolação e duração medida. O executor aceita
20–30 s, com limite de movimento 45 s por defeito incluindo aproximação e um
limite separado de 10 s para preload parado. A fila não é encurtada para caber
na aproximação. Limites mais baixos exigem replaneamento e nova captura.
A captura deve ter >=101 amostras, gaps <=20 ms, ambas as extremidades,
passagem ordenada, limites de velocidade/aceleração, margem de juntas >=5 graus,
zero contactos proibidos e >=8 mm de folga nominal. A telemetria do ensaio real
tem aceitação adicional: gaps <=100 ms e sem repouso interior >=150 ms abaixo
de norma de velocidade articular 0,005 rad/s (rampas de 5% excluídas).

## Ensaio físico definitivo

Com autorização, cena livre e E-stop acessível, iniciar a gravação de vídeo:
braço e garra completos, bancada/obstáculos, tentativa identificável e início/fim.
Não colocar uma pessoa na zona de movimento para filmar. Registar a relação
entre relógio do vídeo e timestamp da sessão, sem inventar sincronização precisa.

```powershell
$py = '.\.venv\Scripts\python.exe'
if (Test-Path '..\.venv\Scripts\python.exe') { $py = '..\.venv\Scripts\python.exe' }
& $py golf.py robot run --config $config --ip $ipRobo --connect --execute --review $revisao --duration 25 --max-total-s 45 --output "$logs\execution.jsonl"
```

Rever os alvos exibidos e só então escrever `MOVE <serial>`. O programa volta a
ler a pose/configuração antes de enviar a aproximação. No address parado, toma
uma pausa própria, carrega a fila completa, verifica e retoma uma vez.
Nunca recupera uma pausa preexistente. `--enable` é opcional explícito após
confirmação e preflight; a sequência normal deixa essa preparação ao docente.
Não há home, reset, limpeza de falhas ou mudança automática de calibração.

Não entrar no volume de movimento. Em perigo usar o E-stop físico; Ctrl+C e
pedidos SDK dependem de rede/PC. Não repetir automaticamente após falha.
O fim não manda regressar ao início. Nova tentativa exige plano a partir da
pose atual e novos nomes de ficheiro.

## Aceitação e comparação

Exigir saída zero, evento `completed_continuous_swing` e `fluidity_acceptance`
verdadeira. Chegar à última pose não basta. Preservar todos os registos, mesmo
se a aceitação falhar. A execução guarda juntas medidas, timestamps de receção,
modo/estado, erros/avisos, fila, comandos e eventos de conclusão/falha.

```powershell
$py = '.\.venv\Scripts\python.exe'
if (Test-Path '..\.venv\Scripts\python.exe') { $py = '..\.venv\Scripts\python.exe' }
Select-String -LiteralPath "$logs\execution.jsonl" -Pattern 'completed_continuous_swing|fluidity_acceptance'
& $py golf.py robot analyze --record "$logs\execution.jsonl" --output "$logs\comparison"
& $py golf.py robot export-log --record "$logs\execution.jsonl" --output "$logs\execution.csv"
```

A comparação produz JSON, CSV e gráfico. Distingue erro face ao tempo de 25 s,
distância geométrica à fila e fluidez. Posições/orientações calculadas das juntas
são reconstruções do modelo, não metrologia externa. Timestamps são estimativas
host, não relógios de controlador inventados. Guardar vídeo com checksum,
configurações medidas e revisão usada; completar [SESSION_RECORD](SESSION_RECORD.md).
Só depois de revisão científica dos dados promover uma cópia sanitizada para
`experiments/physical_final/` e atualizar o relatório. Logs brutos/IPs/serials
permanecem locais até revisão de privacidade.

## Failure recovery

| Situação | Ação antes de nova tentativa |
| --- | --- |
| Robô inacessível | Confirmar IP/sub-rede, cabo, alimentação, acesso exclusivo e rich report |
| Modo/estado/falhas inesperados | Parar, guardar diagnóstico e pedir recuperação manual ao docente |
| Pose inicial incorreta | Ler juntas novamente e replanear a aproximação; nunca assumir home |
| IK falha ou muda de ramo | Guardar retornos/índices, rever frames e cobertura; não interpolar sobre falhas |
| TCP/mundo/carga/geometria incompatíveis | Confrontar leituras e montagem; revalidar a cena em vez de contornar o gate |
| Mode 0/blending/fila não suportados | Guardar versão e acknowledgements; resolver compatibilidade antes de mover |
| Captura com gaps/derivadas/limites rejeitados | Melhorar captura ou reduzir/replanear com limites autorizados; nova revisão |
| Movimento demasiado lento | Medir tempo real, verificar reduced-mode readback e replanear; não aumentar limites para passar |
| `approach:clearance`/contactos/margem | Rever toda a rota e obstáculos reais com docente; não forçar o percurso |
| `duration_budget` | Rever aproximação e duração dentro dos limites; não encurtar a fila aprovada |
| Perda de tracking, report, SDK ou rede | Garantir paragem; E-stop se necessário; analisar logs sem retry automático |
| `STOP_FAILED_USE_PHYSICAL_ESTOP` | E-stop físico imediatamente e intervenção na bancada |
| `FileExistsError` | Nova sessão/nomes; nunca sobrescrever evidência anterior |

Para atingir os 11,85 s físicos será necessário outro perfil autorizado, suporte
no código, validação completa e ensaios progressivos supervisionados. A fila
atual rejeita essa duração. Uma revisão de 25 s não a aprova.
