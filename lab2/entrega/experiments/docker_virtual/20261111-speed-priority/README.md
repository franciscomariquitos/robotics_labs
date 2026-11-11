# Downswing mais r?pido ? prioridade atual

Substitui a exig?ncia anterior de acelera??o sempre positiva por rapidez com travagem suave. Mesma geometria aprovada; teto TCP de 50 cm/s e limites articulares de cada perfil mantidos. A temporiza??o ? C2, com jerk articular limitado a 20 / 40 rad/s? e desacelera??o tangencial permitida at? 0,5 m/s?. Este ?ltimo ? um crit?rio de projeto, n?o um limite identificado do fabricante. A otimiza??o d? peso 4 ao tempo do downswing e peso 1 ao restante percurso; n?o h? prova de ?timo global.

| Refer?ncia anal?tica | Compat?vel: antes ? novo | R?pido condicional: antes ? novo |
|---|---:|---:|
| Tempo total | 16,04 ? **12,67 s** | 7,67 ? **6,65 s** |
| Tempo do downswing | 7,36 ? **4,00 s** (?46%) | 2,90 ? **1,87 s** (?35%) |
| M?dia TCP no downswing | 11,45 ? **21,10 cm/s** (+84%) | 29,09 ? **45,09 cm/s** (+55%) |
| Pico TCP no downswing | 15,14 ? **28,41 cm/s** | 41,49 ? **48,33 cm/s** |
| TCP na bola | 15,14 ? **15,13 cm/s** | 41,49 ? **45,31 cm/s** |
| Travagem tangencial m?xima | **0,187 m/s?** | **0,414 m/s?** |

O compat?vel pode acelerar mais cedo e depois reduzir suavemente at? ? bola. A geometria e o limite guardado de 0,64 rad/s imp?em cerca de 15,9 cm/s como teto local na bola. O r?pido usa at? 1,904 rad/s e exige configura??o e verifica??o pr?prias no laborat?rio; n?o ? compat?vel com o limite guardado de 0,64 rad/s.

Ambos passaram uma valida??o din?mica MuJoCo a 500 Hz: zero contactos proibidos, folga m?nima 8,18 mm e limites do respetivo ensaio respeitados. Os limites instant?neos do modelo (6 / 20 rad/s?) s?o crit?rios separados dos limites de acelera??o da trajet?ria (1 / 4 rad/s?), conforme os JSON; n?o representam medi??es do motor real.

## Ver movimentos e curvas

- [Compara??o velocidade e acelera??o, antes/depois](../../../results/analysis/20261111-speed-priority/comparison.png).
- [Dois novos movimentos MuJoCo a 1?](../../../results/videos/20261111-speed-priority/comparacao-1x.mp4).
- [Compat?vel 12,67 s ? MuJoCo](../../../results/videos/20261111-speed-priority/compativel-12s.mp4).
- [R?pido 6,65 s ? MuJoCo](../../../results/videos/20261111-speed-priority/rapido-6s.mp4).
- [R?pido ? reprodu??o da captura Docker](../../../results/docker/20261111/speed-priority-nominal-diagnostic-01/replay/swing.mp4).

## Ensaios UFACTORY Docker reais desta revis?o

Ambos foram enviados exclusivamente ao controlador virtual em 127.0.0.1. N?o houve liga??o ao rob? f?sico.

O compat?vel abortou o ensaio estrito ap?s 100 alvos, e os dois diagn?sticos ap?s 469 e 337 alvos, devido a atrasos que excederam as prote??es existentes. **N?o existe captura Docker completa deste novo compat?vel.** Os v?deos completos desse perfil s?o MuJoCo e est?o identificados como tal.

O r?pido abortou o estrito ap?s 148 alvos. Completou os 666 alvos em diagn?stico: 6,801 s de envio real para 6,649 s planeados, atraso acumulado m?ximo 152 ms. Esse diagn?stico n?o aprova a temporiza??o. A captura nativa reportou TCP m?ximo 53,42 cm/s e acelera??o articular m?xima 44,60 rad/s?; falhou os crit?rios din?micos. As posi??es virtuais repetidas e os alvos derivados n?o s?o medi??es de motores reais. **Nenhum pico bruto foi eliminado e o teto de 50 cm/s n?o foi relaxado.**

Ver [auditoria nativa com dados brutos](../../../results/docker/20261111/speed-priority-nominal-diagnostic-01/speed-priority-audit.json) e [compara??o e todos os ensaios, incluindo abortados](comparison-and-trials.json).

## Artefactos e utiliza??o no laborat?rio

Novos candidatos: `../20261111-speed-priority-configured` e `../20261111-speed-priority-nominal`, com `retiming.json`, `trajectory.npz`, `servo-targets.json`, valida??o din?mica, curvas e hashes dos construtores arquivados.

Estes candidatos s?o estudos de temporiza??o servo cont?nua. N?o converter estes tempos diretamente para uma fila mode-0: o planeador nativo altera o ritmo. Os comandos e aprova??es f?sicos anteriores continuam vinculados aos seus pr?prios alvos e hashes. A aprova??o anterior de acelera??o positiva n?o se aplica a estes novos perfis; n?o reutilizar revis?es antigas para os autorizar. A nova aceita??o anal?tica permite travagem suave, mas os limites TCP/articulares e a necessidade de valida??o f?sica mant?m-se.

Valida??o de regress?o: 11 testes passaram (candidatos, integridade, ganhos de downswing, limites e prote??es Docker). N?o houve altera??o da configura??o f?sica ou dos limites do controlador. O ?ltimo aborto Docker deixa o bra?o virtual parado pelas prote??es; a prepara??o autom?tica existente permite recuperar apenas o simulador no pr?ximo ensaio.
