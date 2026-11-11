# Atualização: candidato de golfe e duas opções

O [guia de 12/11](../ENSAIO_20261112.md) reúne o candidato compatível de 16,04 s
e o estudo rápido condicional de 7,67 s, com aceleração positiva efetiva no
downswing, Windows/fila e Linux PREEMPT_RT/servo. O perfil quase constante
de 19,84 s foi rejeitado e substituído. Os novos perfis passaram dinâmica
MuJoCo; não têm ainda ensaio Docker/nativo aprovado.
A fila Docker atual completou o ensaio mas reprovou o novo critério de fase.
Os vídeos e comandos anteriores abaixo são históricos; não demonstram esse
novo requisito nem aprovação física.

---

# UFACTORY Studio local — preparação automática para o laboratório

**Candidato mais recente:** curva contínua de **12,70 s**, pico TCP na dinâmica
de **37,96 cm/s**, com [GIF e resultados](../experiments/docker_virtual/20261111-continuous-timing/README.md).
Foi ensaiada em modo servo por Linux dentro do Docker. Os picos brutos e uma
falha na repetição temporal mantêm a qualificação física pendente; o executor
atual aborta quando os intervalos de envio falham. O braço virtual foi reposto
automaticamente no início. Os perfis de 34 s abaixo pertencem ao estudo anterior.

**Atualização da fluidez:** o perfil de 28,538 s ainda tinha 48 picos de
velocidade marcados. O perfil experimental `continuous_smooth_adaptive`,
blending máximo 50 mm, reduziu essa contagem para 3 em 34,244 s. Continua
sem aprovação dinâmica por velocidade/aceleração articulares e amostragem.
O teto TCP foi corrigido para **0,5 m/s**: os 0,2973 m/s dos alvos estão abaixo
desse máximo. Ver a [correção](../experiments/docker_virtual/20261111-tcp-limit-correction/README.md), o
[novo vídeo e a comparação](../experiments/docker_virtual/20261111-smooth/README.md)
e a [preparação do ensaio de 12/11](../ENSAIO_20261112.md).
Os resultados originais abaixo continuam identificados como a fila anterior.

O objetivo é validar o software em casa e reutilizar a evidência: não repetir
simulações completas antes de cada ligação ao robô. A geometria e os dados
MuJoCo aprovados são verificados por hash e por reconstrução, sem nova dinâmica.

O caminho físico continua a exigir as leituras/configuração/montagem atuais,
uma revisão nativa válida do controlador atribuído e autorização de movimento
na bancada. O Docker prepara o software; não qualifica esse equipamento.

## Um comando

PowerShell dentro de `entrega`, Docker Desktop a funcionar e o contentor existente
`uf_software` criado com as portas publicadas exclusivamente em `127.0.0.1`:

```powershell
$py = '.\.venv\Scripts\python.exe'
if (Test-Path '..\.venv\Scripts\python.exe') { $py = '..\.venv\Scripts\python.exe' }
& $py scripts\docker_studio.py all --execute --open-studio
```

O comando inicia o contentor se estiver parado; inicia `/xarm_scripts/xarm_start.sh
6 9` apenas se não houver controlador. Abre o Studio local, liga o SDK 1.18.4,
faz diagnósticos/IK, prepara automaticamente a pose inicial virtual, executa os
265 comandos e gera a comparação. Não precisa de introduzir configurações
físicas nem de escrever confirmações interativas para o Docker.

O comando cria uma pasta nova em `results/docker/<timestamp>/all/`, com `ik/`,
`swing/`, `comparison/` e `summary.json`. Uma falha termina o fluxo sem retries,
sem limpar falhas e sem executar as etapas seguintes. Ficheiros anteriores são
preservados. `--output <pasta-nova>` permite escolher o destino.

## Etapas independentes

```powershell
& $py scripts\docker_studio.py start --open-studio
& $py scripts\docker_studio.py diagnose
& $py scripts\docker_studio.py ik
& $py scripts\docker_studio.py plan
& $py scripts\docker_studio.py swing --execute
& $py scripts\docker_studio.py compare --capture '.\results\docker\<sessao>\swing'
```

`diagnose`, `ik` e `plan` só leem o controlador. `plan` pode reprovar uma
aproximação física a partir da pose zero de arranque; essa reprovação é
preservada. `swing/all --execute` incluem a inicialização virtual descrita abaixo.
`compare` não usa rede. Para observar na aplicação Studio instalada, manter a
ligação a `127.0.0.1`; a opção web usa `http://127.0.0.1:18333`.

## Separação e inicialização virtual

O endereço SDK é fixo em `127.0.0.1`; não existe opção `--ip`. Antes da ligação
é obrigatório comprovar contentor ativo, imagem identificada, portas loopback,
rede isolada, ausência de dispositivos/mounts/privilégios e processo
`xarm6-type9-controller`. A identidade Docker é repetida antes do movimento.
O feedback tem de confirmar seis eixos, tipo 9 e `simulation_robot=true`.
Ligação, freshness, identidade, firmware, TCP, mundo, payload e falhas continuam
a ser verificados. Nunca se seleciona Real Robot, habilitam motores ou alteram
TCP, payload, limites, calibração ou sensibilidade de colisão.

O Docker observado não tem serial e anuncia payload de **0,82 kg**. Estes valores
são conservados exatamente. O perfil físico continua a rejeitá-los; não são
substituídos por valores inventados para passar as validações.

O arranque de fábrica coloca todas as juntas a zero. Com a garra estreita do
modelo, essa pose já tem apenas **3,530 mm** de folga e **3,5°** de margem em J3.
O preflight físico de aproximação reprova e fica guardado em
`swing/approach-plan.json`, com `passed=false`.

Para automatizar este arranque sem pedir posicionamento manual, existe uma
**inicialização exclusiva do Docker**, marcada `DOCKER_FACTORY_ZERO_INITIALIZATION`.
Só admite a pose zero exata e uma passagem articular lenta até ao address.
Audita todo o segmento em passos de no máximo 0,002 rad: sem contactos, sem
violação dos limites articulares e sem diminuir a folga ou margem já existente.
Usa no máximo 0,15 rad/s e 0,3 rad/s². Os critérios próprios e a reprovação física
permanecem visíveis em `virtual-initialization.json`; não se afirma que este
segmento cumpra os 8 mm/5° físicos. Outras poses usam a aproximação normal
auditada, ou bloqueiam. A inicialização nunca está disponível no caminho físico.

Antes de qualquer inicialização, o **swing completo** tem de passar os preflights
originais, incluindo 8 mm, 5°, velocidades e acelerações. A partir do address
reutiliza o executor nativo: hold não móvel, pausa própria, fila completa
confirmada por feedback, uma retoma e captura até pose final/standby/fila vazia.
Não há movimento físico autorizado por um perfil ou captura Docker.

## Resultados medidos em 11/11/2026

Branch experimental: `experiment/ufactory-docker-20261111`. Nenhum push.
Controlador `6,9, ,XX0000,v2.4.0`, SDK `1.18.4`, TCP ativo zero, mundo zero;
referência `outward_bent_20261106`.

| Verificação | Resultado |
| --- | --- |
| SDK contra Docker verdadeiro, identidade Lite 6 e rich reports | Passou |
| FK nominal independente versus feedback/FK do controlador | Passou |
| IK integrada: pedidos realmente enviados | 210/210 soluções válidas |
| Erro IK de posição, média / mediana / P95 / máximo | 0,0000159 / 0,0000137 / 0,0000345 / 0,0000445 mm |
| Erro IK de orientação, máximo | 0,00000837° |
| Continuidade IK por pedidos independentes sem seed | Mudança de ramo no índice 164, t=9,243 s; salto de J1 ≈177,91°, não é mero wrap |
| Plano do swing | 265 comandos exatamente iguais ao plano de referência guardado |
| Inicialização virtual automática e execução completa | Passou; pose final confirmada, 3 473 amostras |
| Duração nativa observada / referência | 64,306 s / 25 s; **não passou** o orçamento nativo de 44 s |
| Distância máxima à polilinha articular | 0,0001529 rad |
| Erro TCP máximo alinhado pela fase do percurso | 0,1371 mm; reconstrução FK, sem metrologia física |
| Folga mínima / contactos proibidos no trace reconstruído | 8,1796 mm / zero |
| Erros/avisos no feedback do swing | Zero |
| Maior repouso interior detetado | 0 s; não se observaram paragens sustentadas |
| Maior lacuna de aquisição | 206,4 ms; **não passou** o critério de 20 ms |
| Aceleração de diferenças finitas dos timestamps host | **Não passou**; 9,85 rad/s² aparentes, não interpretados como aceleração física medida |
| Revisão/execução física | **Pendente e bloqueada** |

O critério agregado de fluidez reprova por lacunas de aquisição, mesmo sem
repouso interior detetado. Jitter e amostras repetidas podem distorcer derivadas;
não se suavizaram os dados para fazer a revisão passar. A duração de 64,31 s é
uma medição do controlador virtual; a causa exata da diferença não foi isolada.
`source_time_s` identifica a fase pretendida e não comanda a chegada a essa hora.

A mudança de ramo IK não foi utilizada para movimentar o swing: os comandos
usam as juntas da trajetória selecionada. A IK nominal quase exata confirma a
coerência geométrica desta implementação virtual, não precisão física absoluta.
Estes 210 pedidos são separados dos 208 pedidos físicos históricos de outra
trajetória. Nenhum resultado histórico foi reetiquetado.

O digest do plano antigo difere do atual porque o código existente já usa o
protocolo de hold não móvel de 12 s, ausente na metadata do plano antigo. Alvos,
velocidades, acelerações, raios e duração foram comparados diretamente e são
iguais. O novo adaptador não mudou esses comandos.

## Evidência e relatório

Registos completos locais: `results/docker/20261111/`. Não são sobrescritos nem
incluídos automaticamente no Git. O conjunto compacto para partilhar encontra-se
em [experiments/docker_virtual/20261111](../experiments/docker_virtual/20261111/README.md).
Inclui tabelas `.tex`, métricas JSON, CSV de IK e gráficos. A comparação usa a
trajetória matemática, os arrays MuJoCo de 11,85 s já guardados e o feedback
Docker real; distingue alinhamento no tempo de alinhamento pela fase.

As reconstruções offline incluem verificações geométricas com MuJoCo, mas
**nenhuma integração dinâmica foi repetida**. Só é necessário repetir a validação
afetada quando se alteram curva, modelo, ferramenta, código ou perfil. Num dia
de laboratório, verificar a integridade e fazer as leituras/preflights atuais;
ver [sequência essencial](../LAB_DAY_QUICKSTART.md). Uma captura Docker nunca é
aceite como `--review` físico: controlador, firmware e interpolação podem diferir.

Referências primárias: [Docker e seleção 6 9](https://docs.supportarticle.ufactory.cc/support_articles/software/how-to-install-ufactory-studio-in-docker.html),
[SDK 1.18.4](https://github.com/xArm-Developer/xArm-Python-SDK/blob/v1.18.4/xarm/wrapper/xarm_api.py).
