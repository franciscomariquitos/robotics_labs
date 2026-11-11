# Fluidez do swing — revisão de 11/11/2026

**Correção posterior:** o limite TCP do Lite6 é **0,5 m/s**, não 0,25 m/s.
O pico alvo de 0,2973 m/s não o excede. Ver a
[reavaliação com o limite correto](../20261111-tcp-limit-correction/README.md).
As medições e os planos desta pasta são históricos, obtidos com o teto antigo;
as versões do código da captura estão preservadas em `code-at-capture`.

A observação do vídeo estava correta. O candidato anterior, de 28,538 s e
blending máximo de 5 mm, tem 48 picos de velocidade marcados no interior do
movimento. O teste `assess_fluidity` verifica paragens prolongadas; passar esse
teste não demonstra velocidade uniforme.

O novo [GIF](replay/swing.gif) e [MP4](replay/swing.mp4) reproduzem os alvos
registados a 1×, com 20 fotogramas/s. Os picos marcados passaram de **48 para
3**, em **34,244 s** em vez de 28,538 s. Pela medida relativa de 20% da mediana,
a contagem também passou de 48 para 3. O andamento ficou mais uniforme, com
um aumento de 5,706 s na duração. Não se eliminou toda a variação de velocidade.
É reprodução no modelo nominal, não filmagem do Studio ou de motores reais.

**Este perfil continua sem aprovação física**, mas o TCP passa com o limite
correto: **0,2973 m/s** pelas velocidades alvo e **0,4794 m/s** pelas diferenças
de posição, ambos <0,5 m/s. Continuam a reprovar velocidade/aceleração
articulares e amostragem. A [auditoria original](audit.json) usou 0,25 m/s;
a decisão corrigida está na reavaliação acima. As [métricas alvo](controller-clock-metrics.json)
permanecem iguais.
As folgas/contactos e o percurso nominal passaram, mas não resolvem essas
reprovações dinâmicas. Não se assumiu que os picos sejam apenas um artefacto
do simulador: a causa continua por demonstrar.

A variante histórica de 34,244 s de `continuous_smooth_adaptive` conserva os 65 alvos
adaptativos, usa raios positivos até 50 mm e até 45% dos percursos TCP
adjacentes. Os comandos usam 60% de cada teto local de velocidade e 35% da
aceleração solicitada: com os parâmetros atuais, até 0,384 rad/s e 0,35 rad/s².
As capturas usaram 0,64 rad/s, 1 rad/s² e 0,25 m/s no TCP. O limite TCP atual
foi corrigido para 0,5 m/s; os outros critérios mantêm-se. Nenhuma configuração
foi enviada a um controlador físico.

A fila inteira continua a ser admitida numa pausa própria antes de uma única
retoma. Apenas o último alvo manda parar. A curva matemática e os arrays
MuJoCo selecionados permanecem iguais; não se voltou a integrar a dinâmica.

As métricas e a decisão por ensaio ficam em [benchmark.json](benchmark.json).
O [gráfico comparativo](uniformity.png) mostra os valores alvo brutos e as
medianas em intervalos de 50 ms. A contagem usa picos com proeminência de pelo
menos 0,08 rad/s, separados por 150 ms, excluindo os primeiros/últimos 5% do
tempo. Também se mede a proeminência relativa de 20% da mediana, para que
simplesmente abrandar o vídeo/movimento não pareça eliminar oscilações.
Estas são medidas descritivas da norma das seis velocidades articulares,
não velocidade TCP constante nem aprovação dinâmica. A revisão estrita
continua a usar os registos sem filtragem.

Os ensaios rejeitados foram conservados, incluindo os respetivos planos e
versões do código em `results/docker/20261111/*/code-snapshot`. A tentativa
de 33,744 s com transições até 90% dos percursos piorou as oscilações e a
auditoria do percurso. O vídeo de 26,243 s em `rejected-26s-replay` também
usou 0,6 rad/s². O seu pico TCP alvo de 0,3003 m/s está abaixo dos 0,5 m/s
corretos: retiro a reprovação por esse valor. A derivada bruta das posições
atingiu 0,8739 m/s e outras verificações continuam reprovadas.

**Nenhum resultado desta pasta aprova execução física.** A qualidade visual,
as velocidades alvo do controlador virtual e a dinâmica dos motores reais
são verificações diferentes. A aprovação exige os dados e os preflights do
controlador atribuído na bancada, conforme o [guia do ensaio](../../../ENSAIO_20261112.md).

O fabricante descreve os parâmetros de transição em
[Motion Characteristics](https://docs.ufactory.cc/user_manual/ufactoryStudio/9.motion_characteristics.html).
As medições desta pasta são do nosso Docker e do modelo nominal; não são
medições publicadas pelo fabricante.
