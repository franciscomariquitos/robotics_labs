# Guia de bancada ? 12/11/2026

## Estado e escolha do computador

Hoje passaram no Docker duas filas de comissionamento com paragens: **55,14 s / 17,73 cm/s de pico TCP** e **41,28 s / 23,81 cm/s**. Os cont?nuos r?pidos continuam reprovados. [Auditorias, ?mbito e falhas](experiments/docker_virtual/20261111-queue-qualification/README.md).


**A aprova??o Docker ? espec?fica do perfil; n?o autoriza o rob? f?sico.** Consultar a [matriz atual](results/lab_day/20261112-queue-package/profiles.json) e executar o verificador abaixo. Um perfil sem auditoria aprovada continua bloqueado.

- **Windows ou Linux normal:** preferir fila nativa (modo 0). O controlador recebe os pontos antes de arrancar; o PC n?o determina cada instante da trajet?ria. Um PC lento ainda pode falhar o carregamento ou a monitoriza??o. O programa aborta em vez de recuperar atrasos.
- **Linux PREEMPT_RT:** servo (modo 1), s? ap?s qualificar rel?gio, rede e chamadas SDK. Windows/WSL n?o substitui essa qualifica??o. A UFACTORY recomenda Linux RT e Ethernet direta para servo: [guia oficial](https://docs.supportarticle.ufactory.cc/support_articles/developer/ufactory-servo-mode-guide.html).
- **Docker:** o pr?prio controlador virtual corre no PC, pelo que a carga tamb?m afeta a simula??o. No rob? real, o controlador ? um equipamento separado. Os picos repetidos nas jun??es nativas n?o desapareceram ao fixar a thread num n?cleo; n?o os atribuir todos ? CPU.

## Perfis dispon?veis

| Perfil | Finalidade | Estado a consultar |
|---|---|---|
| `commissioning_stopped` / `commissioning_stopped_faster` | 55,14 / 41,28 s; 63 segmentos com paragens expl?citas | **Aprovados no Docker para comissionamento**, n?o para swing cont?nuo |
| `native_conservative` / `native_balanced` | Filas preparadas com caps menores; geometria herdada e comandos distintos | Preparados offline; n?o apresentar como ensaiados/aprovados |
| `native_fast` / `native_small_radius` | Ensaios cont?nuos com raios diferentes | Completaram Docker; reprovaram crit?rios din?micos |
| `servo_configured_12s` | C2 de 12,67 s; downswing 4,00 s | MuJoCo aprovado; Docker anterior abortado |
| `servo_nominal_6s` | C2 de 6,65 s; downswing 1,87 s, m?dia 45,09 cm/s | MuJoCo aprovado; Docker diagn?stico completo, din?mica reprovada |

O r?pido de 6,65 s exige aproximadamente **1,905 rad/s** de capacidade articular. O diagn?stico guardado do rob? atribu?do tinha apenas **0,64577 rad/s**. N?o usar esse r?pido com a configura??o atual. O teto TCP continua **0,5 m/s = 50 cm/s**. N?o alterar limites para fazer uma aprova??o passar.

A regra atual permite travagem tangencial suave at? 0,5 m/s?; n?o exige acelera??o sempre positiva. Os executores Windows/Linux reconhecem essa regra apenas nos novos candidatos declarados. As regras e revis?es dos perfis hist?ricos mant?m-se.

## 1. Abrir o ambiente instalado, sem ligar ao rob?

PowerShell, dentro da pasta `entrega`:

```powershell
$py = '.\.venv\Scripts\python.exe'
if (Test-Path '..\.venv\Scripts\python.exe') { $py = '..\.venv\Scripts\python.exe' }
$logs = Join-Path '.\results\physical' (Get-Date -Format 'yyyyMMdd-HHmmss-fff')
New-Item -ItemType Directory -Path $logs | Out-Null
& $py scripts\tomorrow_status.py --output "$logs\package-status.json"
```

O verificador n?o abre sockets, n?o pede IK e n?o repete din?mica. Verifica integridade e distingue aprova??es parciais; aprova??o de comissionamento n?o torna os perfis cont?nuos prontos. Mostra os perfis aprovados no Docker e mant?m `physical_execution_ready: false`. C?digo de sa?da 2 significa pacote alterado ou aus?ncia de qualquer perfil aprovado, n?o autoriza??o para ignorar o problema.

## 2. Identificar o rob? na bancada ? apenas leitura

```powershell
$ipRobo = Read-Host 'IP confirmado do controlador atribuido'
$config = '.\config\fast_session_config.local.json'
& $py scripts\lab_session_probe.py --connect --ip $ipRobo --config $config --output "$logs\probe.json"
```

Comparar serial, firmware, TCP/mundo, payload, limites, estado, motores e reduced mode com a configura??o medida. O ficheiro local ainda tinha `reduced_mode_verified: false`. Confirmar essa condi??o no local com o respons?vel antes de a registar; os programas n?o preenchem flags nem limpam erros. Se mudar rob?, ferramenta, frame ou firmware, a revis?o anterior n?o se aplica.

O modelo usa um TCP nominal de 81,1 mm; o diagn?stico f?sico guardado tinha TCP de flange zero. A verifica??o tem de distinguir os dois, n?o copiar cegamente o offset nominal para o rob?.

## 3. Windows: rever a fila do novo candidato no controlador atribu?do

Selecionar **Simulate Robot** no Studio do controlador atribu?do, modo 0 parado, fila vazia e sem erros. O comando prepara apenas o bra?o virtual automaticamente. N?o usar uma captura Docker como revis?o do equipamento f?sico.

```powershell
$candidato = '.\experiments\docker_virtual\20261111-speed-priority-configured'
$revisao = "$logs\mode0-review.json"
& $py scripts\buffered_golf_session.py record-sim --candidate $candidato --ip $ipRobo --config $config --connect --execute --output $revisao
```

Confirmar `PREPARE SIM <serial>` e `SIMULATE <serial>`. A fila usa um hold inicial de 12 s para carregar todos os pontos e verificar os acknowledgements; esse hold n?o pertence ao tempo do swing. A fila nativa pode ter uma dura??o diferente dos 12,67 s da refer?ncia C2.

**S? se esta revis?o passar todos os crit?rios**, selecionar Real Robot e executar a mesma fila/candidato/configura??o:

```powershell
& $py scripts\buffered_golf_session.py run --candidate $candidato --ip $ipRobo --config $config --connect --execute --review $revisao --output "$logs\mode0-execution.json"
```

Exige `MOVE <serial>`, preflight fresco e aproxima??o auditada desde a pose real. Se a revis?o reprovar, n?o executar fisicamente nem reutilizar uma revis?o de outro perfil. Este comando n?o executa o plano conservador de 63 segmentos; esse ensaio tem identidade pr?pria na matriz.

## 4. Linux RT: alternativa servo

Antes de ligar ao rob?:

```bash
sudo chrt -f 50 ../.venv/bin/python scripts/qualify_servo_timing.py --output results/lab_day/rt-clock.json
```

S? continuar se o rel?gio qualificar e houver Ethernet direta com lat?ncia adequada. O executor volta a medir chamadas SDK e recusa atrasos acima do or?amento. Usar nomes novos para cada sa?da.

```bash
read -r -p "IP confirmado do controlador: " IP_ROBO
sudo chrt -f 50 ../.venv/bin/python scripts/linux_golf_session.py record-sim --candidate experiments/docker_virtual/20261111-speed-priority-configured --ip "$IP_ROBO" --config config/fast_session_config.local.json --connect --execute --output results/lab_day/assigned-servo-review.json
```

Apenas com revis?o aprovada da tabela exata e configura??o/identidade correspondentes:

```bash
sudo chrt -f 50 ../.venv/bin/python scripts/linux_golf_session.py run --candidate experiments/docker_virtual/20261111-speed-priority-configured --ip "$IP_ROBO" --config config/fast_session_config.local.json --connect --execute --review results/lab_day/assigned-servo-review.json --output results/physical/servo-execution.json
```

O candidato nominal de 6,65 s pode ser selecionado explicitamente apenas depois de os limites dispon?veis serem medidos e confirmados. O programa rejeita-o com os limites guardados atuais antes da liga??o.

## 5. Se houver falha

Guardar JSON/JSONL e a mensagem exata; n?o repetir movimento ?s cegas. Erro do controlador, STOP, discrep?ncia de frames/limites, falha de feedback ou revis?o reprovada interrompem o caminho de execu??o. A recupera??o autom?tica usada nos ensaios Docker ? virtual; n?o se aplica ao rob? f?sico.

Os ensaios, incluindo os abortados, e a aprova??o espec?fica de comissionamento ficam em [results/docker/20261111](results/docker/20261111). As curvas e v?deos MuJoCo dos novos tempos ficam no [relat?rio de rapidez](experiments/docker_virtual/20261111-speed-priority/README.md).
