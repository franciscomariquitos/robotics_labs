# Ensaio de 12/11/2026 — duas opções de execução

**Atualização após ensaiar os dois perfis no Docker da UFACTORY:** ambos
completaram os alvos — 16,041 s e 7,786 s — mas **nenhum passou a aprovação
dinâmica nativa**. O rápido completou apenas em modo diagnóstico e o TCP alvo
virtual reportado atingiu 57,95 cm/s. Isso não mede motores reais nem permite
ignorar o teto de 50 cm/s. Ver o
[relatório Docker, dados brutos e vídeos](experiments/docker_virtual/20261111-accelerating-docker/README.md).
Os resultados MuJoCo abaixo continuam válidos no seu âmbito; não substituem
esta reprovação nativa ou a validação física.

**Correção: o perfil anterior de 19,84 s era quase constante e foi rejeitado
pelo utilizador.** Ausência de travagem não satisfaz aceleração efetiva.
Foram retiradas a restrição artificial que limitava todo o swing à velocidade
da bola e a imposição de aceleração zero na bola. Agora há um mínimo positivo
mensurável de aceleração tangencial durante todo o downswing.

| Perfil planeado / MuJoCo | Duração | Rapidez no downswing: topo → bola | Pico TCP na dinâmica | Condição |
| --- | --- | --- | --- | --- |
| Compatível com o teto articular guardado | **16,04 s** | **5,05 → 15,14 cm/s** | cerca de **37,6 cm/s** | Usa 0,64 rad/s e 1 rad/s². É o candidato por defeito. |
| Rápido, com limites articulares superiores | **7,67 s** | **10,31 → 41,49 cm/s** | **48,60 cm/s** | Condicional: precisa de cerca de 1,671 rad/s e 3,90 rad/s² na dinâmica amostrada. A configuração guardada não o suporta. |

![Velocidade e aceleração: referência e simulação dinâmica](results/analysis/20261111-positive-acceleration/speed-and-acceleration.png)

Vídeos a **1×**, a partir das juntas efetivas guardadas na dinâmica MuJoCo:
[perfil compatível, 16,04 s](results/videos/20261111-aceleracao-positiva/compativel-16s.mp4),
[perfil rápido condicional, 7,67 s](results/videos/20261111-aceleracao-positiva/rapido-7s.mp4)
e [comparação lado a lado](results/videos/20261111-aceleracao-positiva/comparacao-1x.mp4).
Mostram também rapidez TCP e aceleração tangencial; não foi repetida a física
para os gerar. A comparação mantém parado o painel rápido depois de terminar.

O rápido **não está demonstrado impossível fisicamente**: exige cerca de
96°/s, abaixo do máximo nominal de 180°/s publicado pelo fabricante. A limitação
guardada de cerca de 37°/s e a falta de qualificação física impedem aprová-lo
agora. É plausível, mas a especificação nominal não demonstra seguimento,
temporização ou ausência de proteções nesta montagem. O ensaio no controlador
atribuído e a configuração efetivamente autorizada continuam necessários.

O teto TCP continua a ser **50 cm/s = 0,5 m/s = 500 mm/s**, em ambos os perfis.
Os 48,60 cm/s referem-se ao TCP nominal na ponta da ferramenta. Na mesma
dinâmica, a flange atingiu 40,74 cm/s; ambos ficam abaixo de 50 cm/s. Ver a
[auditoria dos dois pontos](results/analysis/20261111-positive-acceleration-active-tcp-audit.json).
O estudo rápido foi planeado com tetos articulares de π rad/s e 4 rad/s²,
jerk 40 rad/s³, sem alterar a geometria. Não são limites já confirmados no
equipamento atribuído. O fabricante publica máximo articular de 180°/s;
o diagnóstico físico guardado indicava limite configurado de apenas
0,64577 rad/s. São coisas diferentes. Ver a
[especificação oficial](https://docs.lite6.ufactory.cc/9.technical_specifications.html).

Com a mesma tangente geométrica na bola, atingir 50 cm/s exigiria pelo menos
**2,010 rad/s na junta 1**. Com 0,64 rad/s, o limite instantâneo nesse ponto é
**15,92 cm/s**, independentemente do otimizador. O cálculo está guardado no
[relatório geométrico](results/analysis/20261111-downswing/geometric-speed-bound.json).
Os picos maiores dos perfis antigos aconteciam noutras partes do swing.

Ambas as referências passaram uma nova dinâmica, com zero contactos. No perfil
rápido, o erro TCP máximo foi 0,497 mm e a folga mínima 8,18 mm. A referência
exige pelo menos **0,08 m/s² de aceleração tangencial** no downswing; as velocidades
efetivas do modelo a 500 Hz também crescem em todas as amostras dessa fase,
com mínimo de **0,0706 m/s²**, sem filtragem. Isto verifica o modelo, não os
motores físicos. Não há prova de ótimo global.

| Opção | Computador | Preparação e resultado |
| --- | --- | --- |
| Fila nativa, modo 0 | Windows ou Linux | Novo plano a partir do candidato compatível. Preparação virtual automática. Precisa de revisão nova; a captura Docker de 20,682 s pertence ao perfil anterior e reprovou. |
| Servo contínuo, modo 1 | Linux PREEMPT_RT, SCHED_FIFO | Tabelas exatas a 100 Hz dos perfis de 16,04 s e 7,67 s. Planeamento e dinâmica aprovados; guardas testadas. **Falta qualificação no Linux RT e no controlador atribuído.** |

A fila nativa deixa o controlador determinar a lei temporal; não promete
reproduzir os tempos ou o downswing do servo. Se a revisão reprovar, não
prosseguir fisicamente. O servo também pode ser bloqueado pela temporização,
rede ou feedback. Nenhuma opção está hoje aprovada fisicamente.

## Preparação rápida, sem repetir IK ou dinâmica

PowerShell, dentro de `entrega`, usando o ambiente já instalado:

```powershell
.\scripts\check_lab_ready.cmd --output results\lab_day\offline.json
$py = '.\.venv\Scripts\python.exe'
if (Test-Path '..\.venv\Scripts\python.exe') { $py = '..\.venv\Scripts\python.exe' }
$ipRobo = Read-Host 'IP confirmado do controlador atribuido na bancada'
$config = '.\config\fast_session_config.local.json'
$logs = Join-Path '.\results\physical' (Get-Date -Format 'yyyyMMdd-HHmmss-fff')
New-Item -ItemType Directory -Path $logs | Out-Null
& $py scripts\lab_session_probe.py --connect --ip $ipRobo --config $config --output "$logs\probe.json"
```

`check_lab_ready.cmd` verifica Python, dependências fixadas, hashes e resultados guardados.
Não abre ligação ao robô, não pede IK e não repete a física. `lab_session_probe.py` lê
identidade, firmware, TCP/mundo, payload, limites, estado, rede e formato de
telemetria. Não prepara motores nem limpa erros. IP e configuração têm de
corresponder ao equipamento atribuído.

O lançador `.cmd` evita o bloqueio de `.ps1` observado neste Windows; não muda
a política do sistema. Usar um nome de saída novo em cada verificação.

Rever montagem, garra aberta/vazia, área livre, E-stop, operador, TCP/mundo,
payload, limites e reduced mode com o responsável. O ficheiro local ainda tem
**`reduced_mode_verified: false`**; só confirmar depois da verificação no local.
Os executores não preenchem flags nem alteram parâmetros automaticamente.
Se os limites disponíveis forem inferiores aos necessários, parar e replanear.

O TCP nominal do modelo e o TCP ativo do controlador são distinguidos:
o diagnóstico físico guardado tinha TCP de flange zero. Não copiar cegamente
os 81,1 mm do modelo para a configuração física. Uma revisão visual não resolve
uma diferença de ferramenta, montagem ou calibração.

## Opção Windows — fila nativa

Para inspecionar a fila sem ligação nem movimento:

```powershell
& $py scripts\buffered_golf_session.py plan --config $config --output "$logs\mode0-plan.json"
```

Selecionar **Simulate Robot** no Studio do controlador atribuído. Com modo 0
sem erros, motores preparados pelo operador e fila vazia:

```powershell
$revisao = "$logs\mode0-review.json"
& $py scripts\buffered_golf_session.py record-sim --ip $ipRobo --config $config --connect --execute --output $revisao
```

Confirmar `PREPARE SIM <serial>` e depois `SIMULATE <serial>`. A pose virtual
inicial é preparada automaticamente; esta preparação recusa o robô físico.
A revisão tem de passar **todos** os limites nativos e o critério de downswing.
Os dados brutos são conservados. O ficheiro existir não significa aprovação.
O ensaio Docker atual reprovou e não serve como revisão física.

Só com revisão aprovada deste controlador/fila/configuração, selecionar
**Real Robot**, confirmar o estado atual e executar:

```powershell
& $py scripts\buffered_golf_session.py run --ip $ipRobo --config $config --connect --execute --review $revisao --output "$logs\mode0-execution.json"
```

O executor revê a aproximação desde a pose física atual e pede `MOVE <serial>`.
Mantém os preflights e a paragem por falha. Guarda resultado JSON e diário JSONL.
Não usar uma captura Docker ou uma revisão de outra fila como substituto.

## Opção Linux PREEMPT_RT — servo contínuo

Preparar esse computador **antes do laboratório**: kernel PREEMPT_RT,
permissões para SCHED_FIFO e Ethernet direta. Windows, WSL e um contentor
não qualificam este executor. A UFACTORY recomenda
[Linux RT e 50–200 Hz para servo](https://docs.supportarticle.ufactory.cc/support_articles/developer/ufactory-servo-mode-guide.html).
O servo usa o alvo mais recente, sem a fila de trajetórias do modo 0.

Criar no Linux um ambiente próprio Python 3.12 e instalar o lock; não reutilizar
a pasta `.venv` do Windows. Bash, dentro de `entrega`:

```bash
python3.12 -m venv .venv-linux
.venv-linux/bin/python -m pip install -r requirements-lock.txt
PY=.venv-linux/bin/python
CANDIDATE=experiments/docker_virtual/20261111-accelerating-configured-final
read -r -p 'IP confirmado na bancada: ' ROBOT_IP
CFG=config/fast_session_config.local.json
LOGS="results/physical/$(date +%Y%m%d-%H%M%S)-linux"
mkdir -p "$LOGS"
"$PY" scripts/prepare_lab_day.py --output "$LOGS/offline.json"
"$PY" scripts/lab_session_probe.py --connect --ip "$ROBOT_IP" --config "$CFG" --output "$LOGS/probe.json"
chrt -f 50 "$PY" scripts/qualify_servo_timing.py --output "$LOGS/timing.json"
```

`chrt` exige permissões já atribuídas pelo responsável; o script não altera
kernel ou privilégios. O teste temporal não move o robô. Cada sessão servo
repete uma qualificação curta no próprio processo antes de abrir ligações.

Com **Simulate Robot** selecionado e configuração atual confirmada:

```bash
chrt -f 50 "$PY" scripts/linux_golf_session.py record-sim --candidate "$CANDIDATE" --ip "$ROBOT_IP" --config "$CFG" --connect --execute --output "$LOGS/servo-review.json"
```

Confirmar `SIMULATE SERVO <serial>`; a pose virtual é automática. Só depois
de uma revisão aprovada, selecionar **Real Robot**, com a mesma configuração:

```bash
chrt -f 50 "$PY" scripts/linux_golf_session.py run --candidate "$CANDIDATE" --ip "$ROBOT_IP" --config "$CFG" --connect --execute --review "$LOGS/servo-review.json" --output "$LOGS/servo-execution.json"
```

Para o perfil rápido de 7,67 s, **apenas depois de confirmar limites superiores
no equipamento e atualizar a configuração com esses valores efetivamente
revistos**, selecionar antes da nova revisão:

```bash
CANDIDATE=experiments/docker_virtual/20261111-accelerating-nominal-v3
```

Usar saídas novas e repetir a revisão dessa tabela. Com a configuração atual,
o script rejeita o perfil rápido **antes de abrir qualquer ligação**. O caminho
Linux admite limites dentro dos intervalos do fabricante, mas continua a exigir
readback físico, reduced mode e uma revisão correspondente. Não aumenta limites,
não escreve flags de operador e não transforma uma simulação em autorização.

Pede `MOVE SERVO <serial>`, audita a aproximação física lenta e envia a tabela
congelada. Exige cadência 5–20 ms, atraso e chamada SDK até 2 ms, telemetria
fresca e feedback físico. Um atraso provoca paragem, conserva os envios parciais
e não provoca rajadas de recuperação. A revisão exige rapidez crescente no
downswing e aceleração tangencial positiva efetiva: o mínimo medido exigido é
metade do mínimo analítico, para admitir seguimento imperfeito sem aceitar um
patamar. A fila usa o relógio do candidato para calcular as velocidades médias;
os 20 s internos da grelha de auditoria não abrandam os seus comandos. Além disso,
mantém a tolerância de queda de rapidez de 0,2 cm/s. Não filtra amostras para
aprovar limites. A fase, os mínimos e a tabela ficam ligados à revisão/hash.

O formato da porta 30000 é verificado antes do movimento. A documentação atual
descreve o formato de 784 bytes para firmware V2.7.101+; o firmware físico
guardado é 2.7.1. Não presumir suporte nem atualizar firmware automaticamente:
o probe decide pela leitura real. Ver a
[descrição oficial da telemetria](https://docs.supportarticle.ufactory.cc/support_articles/developer/firmware/data-description-of-tcp-port.html).

## Evidência e limites da preparação

- [Perfil rápido de 7,67 s](experiments/docker_virtual/20261111-accelerating-nominal-v3/README.md).
- [Perfil compatível de 16,04 s](experiments/docker_virtual/20261111-accelerating-configured-final/README.md).
- [Auditoria da aceleração na dinâmica efetiva](results/analysis/20261111-positive-acceleration/dynamics-downswing-audit.json).
- [Revisão de fase Docker modo 0 — reprovada](results/docker/20261111/golf-mode0-20s/phase-audit.json).
- [Verificação final desta correção](results/analysis/20261111-positive-acceleration-final-tests.json). A regressão ampla encontrou apenas uma expectativa antiga que tratava 30 cm/s como inválidos; foi corrigida para rejeitar 51 cm/s e voltou a passar.
- [Inflação histórica por amostragem no Docker](experiments/docker_virtual/20261111-continuous-timing/tcp-sampling-audit/README.md). Não é uma percentagem garantida de erro nos motores reais.
- [Guia anterior arquivado](experiments/docker_virtual/20261111-continuous-timing/docs-at-capture/ENSAIO_20261112.md).

Alvos, geometria e integração dinâmica estão guardados para reutilização.
Na bancada continuam necessárias a confirmação física e uma revisão nativa
da opção escolhida. Não há promessa de zero problemas físicos.
