# Perfis rápidos — medições Docker de 11/11/2026

**Correção do teto TCP:** o máximo do Lite6 é **0,5 m/s**. Os ensaios desta
pasta usaram um teto de projeto de 0,25 m/s, incorretamente apresentado como
limite do robô. Ver a [reavaliação com 0,5 m/s](../20261111-tcp-limit-correction/README.md).
O TCP alvo de 0,404 m/s do ensaio de 20,325 s está abaixo do máximo correto;
a velocidade articular alvo de 0,833 rad/s continua acima dos 0,64 rad/s da sessão.

**Revisão da fluidez após observar o vídeo:** o candidato de 28,538 s abaixo
tem 48 picos de velocidade marcados. Ausência de standby não significa
andamento uniforme. Ver a [comparação posterior e o novo vídeo](../20261111-smooth/README.md).
Esta pasta mantém a experiência anterior; `code_inputs` identifica a versão
do código usada na altura. As quatro fontes entretanto alteradas estão
preservadas em `code-at-capture`, com os SHA-256 originais verificados.

O candidato para qualificação na bancada é **adaptive / raio máximo 5 mm**.
É o mais rápido ensaiado que mantém geometria e velocidades alvo compatíveis
com os limites usados na captura. **A aprovação dinâmica permanece pendente** devido aos
picos e lacunas conservados nos registos; nenhum resultado daqui autoriza
movimento físico.

Visualização do candidato escolhido: [GIF](replay/swing.gif),
[vídeo MP4](replay/swing.mp4) e [proveniência](replay/provenance.json).
É uma reprodução a 1× dos **alvos articulares registados no Docker** durante
28,538 s, desenhada no modelo nominal MuJoCo. Não é uma gravação do ecrã do
Studio nem dos motores físicos. Não se voltou a integrar a dinâmica nem se
enviaram comandos. A interpolação entre amostras serve apenas para desenhar
os fotogramas; não altera os registos ou a auditoria. A repetição do GIF
reinicia a visualização, sem representar um movimento de regresso.

| Experiência | Comandos | Duração medida (s) | Decisão |
| --- | ---: | ---: | --- |
| Referência anterior, raio máximo 0,5 mm | 265 | 64,306 | Referência histórica local |
| Velocidades pelo limite local, raio máximo 0,5 mm | 265 | 63,850 | Ganho desprezável |
| 65 nós uniformes + fases, raio máximo 5 mm | 73 | 29,638 | Geometria passou; qualificação dinâmica pendente |
| Amostragem adaptativa, raio máximo 5 mm | 65 | 28,538 | **Candidato escolhido para a bancada** |
| Amostragem adaptativa, maior blending limitado pelos segmentos | 65 | 20,325 | **Sem aprovação**: velocidade articular alvo acima do teto da sessão; TCP alvo abaixo dos 0,5 m/s corretos |

O teste com apenas 33 nós uniformes não foi executado: o estudo offline mostrou
aproximação com 8,21 mm de erro TCP, excessiva face às alternativas disponíveis.
Uma tentativa de preparação com dados rich desatualizados também foi bloqueada
antes do movimento. Os registos completos dessas tentativas foram preservados.

O candidato foi planeado com 0,64 rad/s, 1 rad/s² e teto nominal TCP 0,25 m/s.
Este último era a restrição antiga do projeto, agora corrigida para 0,5 m/s.
Amostragem adaptativa: nós de fase mantidos; erro de corda amostrado limitado a
0,006 rad por junta, 2 mm no TCP e 0,5°; auditoria nominal de cada segmento a
passos <=0,002 rad. O blending fica ainda limitado a 45% dos comprimentos TCP
adjacentes. Só o último comando pára; não há waits de paragem entre pontos.

Na captura escolhida: erro TCP máximo por alinhamento de fase **1,925 mm**,
orientação máxima **0,483°**, zero standby intermédio. A comparação geométrica
não substitui a avaliação dos tempos e derivadas. A alternativa de 20,325 s
também passou a geometria, mas não os limites dinâmicos: não foi promovida só
porque terminou mais depressa.

`plan.json` congela a fila escolhida. `comparison.json`, `audit.json` e
`controller-clock-metrics.json` guardam resultados/limitações. O `manifest.json`
liga os ficheiros compactos e os registos completos por SHA-256. `benchmark.json`
mantém as experiências separadas e `benchmark.png` compara as durações.

A porta 30000 distingue juntas alvo e juntas físicas: no simulador os campos
físicos podem permanecer zero. Os timestamps e alvos são guardados sem
resampling. Nos picos observam-se duplicações momentâneas de velocidade e
grandes acelerações; podem estar relacionadas com a execução/cadência virtual,
mas essa causa não foi demonstrada. Não foram eliminadas nem aceites como
medição válida da dinâmica física.

Não se repetiu a integração MuJoCo para esta procura. Foram usados a curva e os
arrays aprovados, auditorias geométricas e execuções reais do SDK contra Docker.
Os resultados físicos anteriores e os 208 pedidos IK históricos não entram
nesta comparação.

[Guia para o ensaio de 12/11](../../../ENSAIO_20261112.md).
