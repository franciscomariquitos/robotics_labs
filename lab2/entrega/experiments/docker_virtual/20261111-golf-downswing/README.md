# Candidato com downswing crescente — 11/11/2026

Este candidato substitui o perfil de 12,703 s para o requisito de golfe do
Lab 1. O anterior era contínuo, mas perdia 11,98 cm/s desde o máximo do downswing
até à bola. Não cumpria o requisito de rapidez crescente.

![Rapidez TCP antes e depois](downswing-comparison.png)

A mudança temporal C2 conserva o caminho `outward_bent_20261106`. A rapidez
cresce de 5,170 para 15,572 cm/s entre o topo e a passagem pela bola virtual;
a aceleração tangencial mínima é positiva, 6,39e-5 m/s². O máximo global ocorre
nessa passagem. A definição é `v · a / ||v||`: aceleração centrípeta por
curvatura não significa travagem. A rapidez crescente do Lab 1 foi confirmada
nos ficheiros `lab1/golf_swing/simular.py` e `arco_taco.py`, sem copiar os
parâmetros humanos para o Lite6.

| Quantidade | Resultado |
| --- | --- |
| Duração da referência | 19,836603 s |
| Topo / passagem / saída | 5,816031 / 11,370262 / 12,311898 s |
| Teto TCP mantido | 0,5 m/s = 50 cm/s |
| Pico TCP na dinâmica | 0,155746 m/s |
| Pico articular na dinâmica | 0,627319 rad/s |
| Aceleração articular amostrada | 0,984440 rad/s² |
| Aceleração instantânea do modelo | 4,937759 rad/s²; critério separado 6 |
| Erro TCP máximo / folga mínima | 0,168584 mm / 8,179655 mm |
| Contactos proibidos | 0 |

O teto articular de 0,64 rad/s respeita o último limite físico guardado de
0,64577 rad/s. O critério de trajetória é 1 rad/s², jerk 20 rad/s³. O valor de
15,57 cm/s resulta deste candidato sob estas restrições, sem baixar o teto TCP.
Não há demonstração de ótimo global.

`manifest.json` fixa por SHA-256 os oito ficheiros do candidato e o código de
geração/auditoria. `trajectory.npz` contém a referência; `simulation-motion.npz`
é a integração dinâmica; `servo-targets.json` é a tabela a 100 Hz.
`realism-audit.json` audita a referência analítica, não os motores.

As duas opções estão no [guia da bancada](../../../ENSAIO_20261112.md):

- **Modo 0 / Windows:** 60 comandos, ensaio Docker completo em 20,682 s,
  4 756 amostras. A fila **reprovou** o downswing nos dados alvo: queda máxima
  21,14 cm/s. Isto não mede os motores nem permite aprovar a opção física.
  A fila não reproduz exatamente a lei temporal C2.
- **Modo 1 / Linux RT:** tabela exata, guardas de temporização, configuração
  e feedback. Testes com mocks e bloqueio de Windows antes da ligação.
  Ainda sem qualificação num host PREEMPT_RT ou no robô real.

Os 27 testes adicionais e os 18 de regressão passaram. A verificação offline
não abre rede e reutiliza resultados. Nenhuma simulação aprova a montagem,
ferramentas, calibração ou o movimento físico de amanhã.
