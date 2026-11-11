# Perfis novos ensaiados no controlador UFACTORY Docker

**Os dois percursos completaram todos os alvos. Nenhum passou a aprovação
dinâmica nativa.** O perfil rápido só completou no ensaio diagnóstico, que
conserva todos os alvos sem rajadas e mede o atraso acumulado. Não é uma
aprovação da temporização planeada ou dos motores reais.

| Perfil | Planeado | Primeiro → último envio | Alvos enviados | Temporização virtual |
| --- | --- | --- | --- | --- |
| Compatível | 16,0401 s | **16,0413 s** | **1 606 / 1 606** | Passou a guarda virtual de intervalos 5–20 ms e atraso até 10 ms. |
| Rápido | 7,6668 s | **7,7856 s** | **768 / 768** | Diagnóstico, sem qualificação temporal; intervalo máximo 22,13 ms. |

O atraso adicional no rápido foi 118,79 ms. As tentativas estritas anteriores
foram abortadas pelas guardas de cadência; estão conservadas. A correção do
emissor passou a esperar antes de um envio que ficaria demasiado próximo do
anterior. Não foram aumentadas as tolerâncias do caminho estrito. O caminho
diagnóstico é explicitamente separado e nunca autoriza execução física.

## Vídeos dos dados efetivamente recebidos do Docker

- [Compatível — MP4](../../../results/docker/20261111/accelerating-configured-servo-02/replay/swing.mp4)
  e [GIF](../../../results/docker/20261111/accelerating-configured-servo-02/replay/swing.gif).
- [Rápido, diagnóstico — MP4](../../../results/docker/20261111/accelerating-nominal-servo-diagnostic-01/replay/swing.mp4)
  e [GIF](../../../results/docker/20261111/accelerating-nominal-servo-diagnostic-01/replay/swing.gif).

São replays a 1× dos **alvos nativos registados no controlador virtual**,
desenhados no modelo nominal. Não são os vídeos anteriores da dinâmica MuJoCo,
uma gravação do ecrã do Studio ou uma filmagem física. A interpolação visual
não é usada para aprovar velocidade/aceleração. A janela visível exclui o
pequeno início imóvel: 15,9727 s e 7,7268 s, respetivamente; os tempos totais
de envio estão na tabela acima. Repetir o GIF reinicia o replay, sem inventar
um movimento de retorno.

## Dados brutos: reprovação preservada

| Quantidade reportada pelo controlador virtual | Compatível | Rápido diagnóstico |
| --- | --- | --- |
| Pico TCP por `J(q)·qdot` reportado | **39,07 cm/s** | **57,95 cm/s** |
| Pico de aceleração articular alvo reportada | 17,78 rad/s² | 53,80 rad/s² |
| Maior queda de rapidez no downswing | 4,33 cm/s | 6,17 cm/s |
| Aceleração tangencial positiva nativa | **Reprovou** | **Reprovou** |
| Aprovação física | **Não** | **Não** |

Os 57,95 cm/s excedem o teto de 50 cm/s **nesta grandeza alvo virtual**.
Não são uma medição de motores. Não foram filtrados, limitados no gráfico ou
descartados para obter aprovação. Ambos reprovam a aceleração e a continuidade
pretendida nos dados nativos; o compatível também excede ligeiramente o seu
teto articular de 0,64 rad/s.

As diferenças de posições brutas dão picos ainda maiores: 151,40 e 239,93 cm/s.
Cerca de 59,46% e 57,08% dos intervalos têm posições repetidas. Esta publicação
por patamares torna essas diferenças uma grandeza diferente de velocidade de
motor. A análise anterior já demonstrava essa inflação; não demonstra que os
novos picos possam ser ignorados, nem que o movimento físico vá respeitar o teto.

A geometria recebida mantém-se junto aos segmentos de entrada: desvio máximo
de 1,62e-7 rad e 2,66e-5 rad. O rápido contém posições intermédias entre alvos;
por isso a auditoria v2 projeta nos segmentos, em vez de tratar a distância a
um nó discreto como erro geométrico. Os relatórios v1 e todos os dados brutos
continuam guardados. Esta correção não muda a reprovação dinâmica.

## Evidência

- Compatível: [auditoria v2](../../../results/docker/20261111/accelerating-configured-servo-02/acceleration-audit-v2.json),
  [gráfico sem filtragem](../../../results/docker/20261111/accelerating-configured-servo-02/acceleration-audit-v2.png),
  [captura nativa](../../../results/docker/20261111/accelerating-configured-servo-02/capture.json).
- Rápido: [auditoria v2](../../../results/docker/20261111/accelerating-nominal-servo-diagnostic-01/acceleration-audit-v2.json),
  [gráfico sem filtragem](../../../results/docker/20261111/accelerating-nominal-servo-diagnostic-01/acceleration-audit-v2.png),
  [captura nativa](../../../results/docker/20261111/accelerating-nominal-servo-diagnostic-01/capture.json).
- Tentativas anteriores: `accelerating-configured-servo-01`,
  `accelerating-nominal-servo-01` a `04`, em `results/docker/20261111`.
  A primeira tentativa nominal foi recusada antes do swing porque a pose
  inicial já não correspondia à aproximação guardada; passou a ser reconstruída
  uma aproximação virtual lenta e auditada automaticamente.
- [Reposição automática no address](../../../results/docker/20261111/accelerating-final-address/final-state.json): modo 0, state 2.

Foi usado o mesmo controlador virtual Lite6 6/9, firmware 2.4.0, acessível
apenas por loopback, com prova de isolamento antes do movimento. Não foram
alterados TCP, payload, calibração, firmware ou configurações do robô real.
As tabelas originais não foram alteradas e a dinâmica MuJoCo não foi repetida.

O resultado demonstra entrega dos percursos ao controlador virtual e expõe
problemas de cadência e de grandezas nativas. **Não confirma a aceleração
contínua nem o teto TCP para execução física.** A qualificação do host RT e a
revisão no controlador atribuído com feedback físico continuam pendentes.
