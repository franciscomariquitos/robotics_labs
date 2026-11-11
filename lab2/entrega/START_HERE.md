# Guia para o laboratório — Lite 6

Segue os passos pela ordem apresentada. Todos os comandos são para **Windows
PowerShell**, aberto na pasta `entrega` desta versão.
Não precisas de ativar o ambiente Python.

**Objetivo da primeira sessão:** validar e executar o swing contínuo com a
referência de **25 s**. O vídeo MuJoCo dura **11,85 s**; esse tempo ainda não está
implementado/validado para execução física neste lançador. A duração real é
medida pelo controlador. A aproximação ao início é um movimento separado.

## 0. Antes de sair para o laboratório

Usa CPython **3.12**. Neste computador, executa:

```powershell
$py = '.\.venv\Scripts\python.exe'
if (Test-Path '..\.venv\Scripts\python.exe') { $py = '..\.venv\Scripts\python.exe' }
.\lab.cmd check --tests
& $py .\scripts\verify_outputs.py
.\lab.cmd preview
```

Os dois primeiros comandos devem terminar com código zero e `passed: true`
no JSON. O preview deve mostrar o swing selecionado. Fecha a janela antes
de continuar. `hardware_ready: false` é esperado nesta verificação offline.

Se o ambiente ou o modelo estiverem em falta, instala-os **antes de ir**, com
Internet, e repete as verificações:

```powershell
powershell -ExecutionPolicy Bypass -File .\setup_lab.ps1
```

Leva o computador com o ambiente Python comum, `vendor/` desta versão e a configuração local em `config/`.
Esses ficheiros locais não vêm todos num clone do GitHub. Num computador novo,
segue primeiro a [instalação no README](README.md#install-and-run).

## 1. Ao chegar: preparar a bancada e a ligação

Com o docente/responsável, confirma a montagem, os cabos, a zona livre e o
procedimento de paragem de emergência. A configuração prevista é a **garra
estreita original, aberta e vazia**. A bola é virtual; não há taco nem impacto.
Uma ferramenta ou montagem diferente exige rever o modelo e o percurso.

Liga o computador por Ethernet ao controlador. Usa o endereço IP e a
configuração de rede indicados no laboratório. Mantém um único processo a
enviar comandos de movimento; o Studio será usado para observar e preparar
os modos, sem executar outro programa em paralelo.

Abre o Studio e confirma qual é o braço/controlador atribuído. No PowerShell:

```powershell
$ipRobo = Read-Host 'IP do controlador confirmado no laboratorio'
$configLab = '.\config\fast_session_config.local.json'
$sessao = Get-Date -Format 'yyyyMMdd-HHmmss-fff'
$pastaLogs = Join-Path '.\results\physical' $sessao
New-Item -ItemType Directory -Force -Path $pastaLogs | Out-Null
$revisao = Join-Path $pastaLogs 'studio-review.json'
$logExecucao = Join-Path $pastaLogs 'execucao.jsonl'
```

Mantém este terminal aberto: os passos seguintes usam estas variáveis.
Para uma nova tentativa, volta a executar este bloco com um novo `$sessao`;
os registos de uma tentativa anterior não são sobrescritos.

## 2. Ler o controlador, sem mover o braço

O primeiro diagnóstico não depende de uma configuração local já preenchida:

```powershell
.\lab.cmd diagnose --connect --ip $ipRobo --output "$pastaLogs\diagnostico.jsonl"
```

Este comando lê identidade, firmware, juntas, TCP, carga, modo, estado e falhas.
Não ativa motores, não limpa erros e não comanda movimento.

Confirma no resultado:

| Campo | O que confirmar |
| --- | --- |
| `robot_serial` / `firmware_version` | Correspondem exatamente ao controlador atribuído |
| `axis` / `device_type` | Lite 6 de seis eixos: `6` / `9` |
| `error_code` / `warning_code` | Ambos zero antes de iniciar um ensaio |
| `simulation_robot` | Indica se o controlador está em simulação ou em modo real |
| `tcp_offset_mm_rad`, `world_offset_mm_rad`, `payload` | São os valores da montagem/configuração revistos na bancada |

Se a ligação falhar, resolve IP, rede, cabo ou controlador antes de continuar.
Um erro/aviso ativo deve ser analisado com o docente; os scripts não o limpam.

## 3. Confirmar a configuração usada pelos comandos

O perfil usado pelo lançador é **`config/fast_session_config.local.json`**. Se estiver
em falta, cria-o a partir do modelo, sem substituir um ficheiro existente:

```powershell
if (-not (Test-Path -LiteralPath $configLab)) {
    Copy-Item -LiteralPath '.\config\fast_session_config.template.json' -Destination $configLab
}
notepad $configLab
```

Revê com o docente os valores do diagnóstico e da montagem:

| Campo | Como preencher/rever |
| --- | --- |
| `robot_ip` | O mesmo IP confirmado no passo 1 |
| `robot_serial`, `firmware_version` | Copiar exatamente o diagnóstico, incluindo a string completa do firmware |
| `sdk_version`, `motion_profile`, `reference_frame` | Manter `1.18.4`, `mode0_fast_swing`, `robot_base`; o lançador escolhe o executor contínuo |
| `T_world_base` | O adaptador atual exige a base da cena coincidente com a base do robô |
| `T_flange_tcp` | Matriz 4×4 correspondente ao TCP ativo; translações em metros. Não assumir automaticamente o offset de 81,1 mm do modelo |
| `controller_world_offset_mm_rad` | O adaptador exige offset zero, confirmado por leitura; não o altera automaticamente |
| `payload_kg`, `payload_cog_mm` | Valores revistos para a configuração real do controlador; não adivinhar carga nem centro de gravidade |
| `gripper_variant` | `narrow`, correspondente à garra original modelada |
| `joint_speed_limit_rad_s`, `joint_acc_limit_rad_s2`, `tcp_speed_limit_m_s` | Limites revistos para o ensaio; valores em rad/s, rad/s² e m/s |
| Verificações booleanas | Só marcar como verdadeiras depois de realizar a verificação correspondente |

A configuração local existente usa cerca de **37°/s**, **1 rad/s²** e
**250 mm/s**. Confirma os valores efetivos no teu ficheiro e no controlador.
Se os limites disponíveis forem menores, é necessário replanear com esses
limites. A existência de um ficheiro antigo não confirma a montagem de hoje.

`mode0_interpolation_reviewed` regista a revisão prévia do funcionamento dos
comandos mode 0; a trajetória nativa ainda tem de passar a captura do passo 4.
Um TCP diferente dos casos suportados, um offset de mundo não nulo ou uma
geometria diferente deve ser resolvido antes do ensaio, sem contornar o bloqueio.

## 4. Ensaiar primeiro no Studio, com o braço simulado

Seleciona manualmente **Simulate Robot** no Studio, ligado ao **mesmo
controlador** que vais usar no ensaio físico. Segundo o
[manual do Studio](https://docs.ufactory.cc/user_manual/ufactoryStudio/4.live_control.html),
o modo simulado mantém o braço físico imóvel, mas alterações de configuração
também se aplicam ao controlador real. Confirma essa seleção antes de comandar
qualquer pose. Um preview MuJoCo não substitui este ensaio.

Confirma por leitura que `simulation_robot` passou a `true` e que a identidade
continua a mesma:

```powershell
.\lab.cmd diagnose --config $configLab --ip $ipRobo --connect --output "$pastaLogs\diagnostico-studio.jsonl"
```

Prepara no Studio apenas o braço **simulado** em mode 0, pronto para receber
comandos, sem erros/avisos e com a fila vazia. Coloca-o na pose inicial, em graus:

```text
[J1, J2, J3, J4, J5, J6]
[11.459373, 13.184262, 28.459724, 0, -35, 0]
```

Esta pose é a do swing, não a posição inicial genérica do Studio. Não copies
este comando de posicionamento para o braço físico sem uma aproximação revista.

Grava a execução interpolada pelo controlador:

```powershell
.\lab.cmd record-studio --config $configLab --ip $ipRobo --connect --execute --duration 25 --max-total-s 45 --output $revisao
```

Escreve `SIMULATE <serial>` apenas quando a seleção e a identidade estiverem
confirmadas. Substitui `<serial>` pelo número apresentado pelo programa.

O programa verifica o início, pausa o controlador simulado, carrega a fila
completa de 265 comandos e retoma-a uma vez. Observa o braço completo, a garra,
as folgas e a continuidade. Durante este ensaio, o braço físico deve permanecer
imóvel. Se houver movimento físico inesperado, usa a paragem de emergência.

**Só avança se o comando terminar sem erro**, imprimir `Native review:` e o
diário `studio-review.jsonl` registar `native_review_passed`. A existência do
JSON, por si só, não significa aprovação: o ficheiro também pode ficar guardado
quando a validação final rejeita a captura.

Não uses um registo de outro controlador, de outro tempo, de outra fila ou de
outros limites. Se a fila pausada for rejeitada ou a telemetria for insuficiente,
resolve essa incompatibilidade antes do ensaio físico. Não há fallback aprovado
para ignorar a revisão ou executar o swing aos solavancos.

## 5. Planear a aproximação ao braço real, ainda sem mover

Depois do ensaio simulado aprovado, seleciona manualmente **Real Robot**.
Confirma novamente montagem, ferramenta, TCP, carga e zona livre. Prepara com
o docente os motores prontos, **mode 0**, feedback **state 2**, fila vazia e
reduced mode com os limites revistos. Estados de pausa, stop ou erro exigem
análise/recuperação na bancada; o script não os recupera automaticamente.

```powershell
.\lab.cmd diagnose --config $configLab --ip $ipRobo --connect --output "$pastaLogs\diagnostico-real.jsonl"
.\lab.cmd plan --config $configLab --ip $ipRobo --connect --review $revisao --duration 25 --max-total-s 45 --output "$pastaLogs\plano-real.jsonl"
```

Estes comandos **não movem** o braço. No plano, exige `passed: true`,
`native_geometry_verified: true` e `execution_ready: true`, sem falhas.
`execution_ready` aprova as verificações desse plano/revisão, não é uma garantia
geral de segurança física. Revê os `approach_segments`, a rota e as folgas
mostradas. A pose inicial usada vem da leitura atual do robô.

Se o braço se mover ou a configuração mudar depois do plano, volta a planear.
Uma alteração que afete a fila ou a validade do ensaio Studio exige nova captura.

## 6. Fazer o ensaio físico autorizado

Com a zona livre e a paragem de emergência acessível:

```powershell
.\lab.cmd run --config $configLab --ip $ipRobo --connect --execute --review $revisao --duration 25 --max-total-s 45 --output $logExecucao
```

O programa volta a ler o braço, recalcula/verifica a aproximação e apresenta os
alvos. Revê-os e escreve `MOVE <serial>` apenas quando estiver tudo confirmado.

O movimento começa pela aproximação à pose inicial; pode incluir uma preparação
de J5. Só depois começa o swing contínuo, sem esperas de paragem intermédias.
O alvo da referência é 25 s; o orçamento de movimento é 45 s incluindo a
aproximação. O carregamento parado da fila tem um limite separado de 10 s.
O tempo medido pelo controlador pode diferir do alvo.

Observa a execução sem entrar no volume de movimento. Se houver perigo, usa
a paragem de emergência física; Ctrl+C e os pedidos de stop do programa
dependem do computador/rede. Não reinicies automaticamente depois de uma falha.

No fim, verifica o registo:

```powershell
Get-Content -LiteralPath $logExecucao -Tail 5
Select-String -LiteralPath $logExecucao -Pattern 'completed_continuous_swing'
```

Exige saída sem erro, evento `completed_continuous_swing` e aceitação de fluidez
com `passed: true`. Chegar à última pose não basta. O programa não manda regressar
ao início; qualquer repetição exige um novo plano a partir da pose atual e novos
nomes de ficheiro. Guarda os registos reais para o relatório.

## 7. Sobre chegar aos 11,85 s da simulação

O procedimento acima usa o perfil de **25 s atualmente preparado**. O lançador
só aceita referências de **20–30 s** e o planeador também impõe limites de
velocidade/aceleração. `--duration 11.85` é rejeitado; aumentar só os números
no JSON também não implementa esse tempo.

Os picos da referência de 11,85 s são aproximadamente **69°/s**, **0,414 m/s**
no TCP e **1,52 rad/s²**. São superiores aos limites locais deste ensaio. Os
máximos nominais de velocidade do Lite 6 não qualificam esta trajetória.

Para estudar esse tempo, é preciso preparar/rever um perfil e suporte no código
para os limites autorizados, validar toda a trajetória e a aproximação, gravar
uma nova fila em Studio e fazer ensaios físicos progressivos supervisionados.
Uma revisão dos 25 s não aprova a fila dos 11,85 s. Essa etapa fica separada
da primeira execução; não desatives verificações para a tentar durante a apresentação.

## Se aparecer um erro

| Mensagem/situação | O que fazer antes de repetir |
| --- | --- |
| Ambiente/modelo em falta | Executar `setup_lab.ps1` com Internet e repetir os checks offline |
| Ligação falhou / rich report ausente | Confirmar IP, rede, cabo, controlador e processo que o está a usar |
| Identidade, TCP ou payload diferentes | Confrontar diagnóstico, configuração e montagem com o docente |
| `mode`, `state`, erros/avisos ou fila inesperados | Parar a tentativa e rever o estado no Studio; sem reset automático |
| `approach:clearance`, contactos ou falta de margem | Não forçar a aproximação; rever a cena e, se autorizado, reposicionar e voltar a ler/planear |
| `duration_budget` ou limites reduzidos incompatíveis | Replanear dentro dos limites autorizados; não aumentar limites só para passar |
| Captura com lacunas, pausas, fila rejeitada ou revisão incompatível | Guardar os logs e resolver no controlador; não avançar para o braço real |
| `FileExistsError` | Criar uma nova sessão no passo 1 e usar novos ficheiros |
| Falha durante movimento | Garantir paragem, analisar a causa e rever o início antes de uma nova tentativa |

Os logs ficam em `results/physical/<sessao>/` nesta versão e estão excluídos do Git.
Não publiques IPs, identificadores ou registos brutos sem revisão.

Referências: [execução contínua](docs/CONTINUOUS_EXECUTION.md),
[estados do controlador](https://docs.ufactory.cc/user_manual/ufactoryStudio/10.motion_mode_and_state.html)
e [segurança Lite 6](https://docs.lite6.ufactory.cc/1.safety.html).
O [relatório atual](report/main.tex) distingue as
[evidências históricas](experiments/physical_preliminary/README.md) do ensaio
definitivo pendente. A versão completa do relatório histórico mantém-se em
`lab2/full-research:lab2/report.zip`.
