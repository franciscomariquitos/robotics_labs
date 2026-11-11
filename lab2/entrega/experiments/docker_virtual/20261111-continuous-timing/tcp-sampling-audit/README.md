# Quanto do pico TCP é publicação/amostragem?

[Gráfico da comparação e detalhe do pico](sampling-attribution.png) ·
[Resultados numéricos](sampling-attribution.json)

**Para o pico de 93,603 cm/s, a inflação aparente do gráfico é cerca de 2,49×.**
Isto quantifica o cálculo sobre alvos publicados pelo controlador virtual;
não é uma percentagem do erro físico causada exclusivamente pelo Docker.

| Quantidade | Resultado |
|---|---:|
| Pico TCP da curva planeada | 37,933 cm/s |
| Pico TCP calculado de J(q) × velocidade articular reportada pelo Docker | 38,008 cm/s |
| Pico por diferenças finitas das posições publicadas | 93,603 cm/s |
| Intervalos com posição exatamente repetida | 58,91% |
| Intervalo mediano entre reports | 4,105 ms |
| Intervalo nominal entre alvos enviados | 9,9945 ms |

No pico, entre os alvos **994 e 995**, há um deslocamento de **3,75349 mm**.
Os dois envios estão separados por **9,9945 ms**, correspondendo a **37,556 cm/s**
de velocidade média nesse segmento da tabela. O report repete a posição antiga
antes de publicar a nova. A diferença finita usa apenas **4,010 ms** para o
mesmo salto e dá **93,603 cm/s**. A inflação deste indicador é **56,047 cm/s**,
cerca de 60% da altura do pico bruto. As velocidades articulares reportadas,
convertidas para o TCP, dão **37,59–37,63 cm/s** nas duas amostras desse pico.

Todas as posições publicadas encontram correspondência nos alvos de entrada,
com erro euclidiano máximo de **1,69×10⁻⁷ rad** nas seis juntas. Isso identifica
uma sequência de alvos discretos repetidos, com arredondamento float32, em vez
de medições densas de um movimento físico contínuo.

## Reconstrução sem novo movimento

A reconstrução a partir dos IDs de alvos observados dá **93,60324 cm/s** e
**231,59998 m/s²**, contra os **93,60301 cm/s** e **231,60152 m/s²** do gráfico
bruto. Esta reconstrução usa a identificação de alvos observada; não é uma
previsão temporal independente.

Uma segunda reconstrução usa os timestamps dos envios e uma única translação
temporal ajustada, cerca de 2,25 ms. Reproduz 89,63% dos IDs no interior e
também o pico de **93,60324 cm/s**. Uma terceira usa envios perfeitamente
uniformes, mantendo os timestamps dos reports: também reproduz o pico e gera
**231,543 m/s²** de aceleração bruta. Portanto, esses máximos podem ser criados
pela publicação por degraus e pela derivação, mesmo sem jitter nos envios.
Não se filtrou a captura para obter aprovação; os dados brutos mantêm-se.

## O que esta análise não demonstra

Os 38,008 cm/s são calculados de velocidades **alvo** reportadas pelo simulador.
Não são medição da ferramenta real. A análise não identifica separadamente a
contribuição física de Docker, máquina virtual Linux, SDK, simulador do
controlador e sistema de reports. O modelo nominal também precisa de
correspondência com o TCP real.

Os picos articulares reportados de **0,66881 rad/s** e **16,1577 rad/s²**, bem
como o aborto do ensaio temporal estrito, continuam registados e por qualificar.
O ensaio físico permanece pendente. Esta análise explica sobretudo por que
o pico TCP por diferenças finitas não deve ser tratado como uma velocidade
física medida de 93,6 cm/s.

Dois testes independentes verificam o método: um movimento contínuo de 40 cm/s,
publicado a 100 Hz e lido a 250 Hz, produz diferenças finitas de 100 cm/s e
250 m/s²; o segundo verifica o alinhamento por uma única constante temporal.
Não foi executado nenhum movimento novo nem nenhuma integração dinâmica.
