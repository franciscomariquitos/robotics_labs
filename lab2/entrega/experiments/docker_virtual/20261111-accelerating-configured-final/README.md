# Perfil compatível com o teto articular guardado

Substitui o perfil quase constante de 19,84 s: **16,0401 s**, com aceleração
tangencial efetivamente positiva durante todo o downswing. A referência cresce
de **5,0511 para 15,1355 cm/s** nessa fase; mínimo de aceleração 0,0098736 m/s².
O máximo global de rapidez é cerca de **37,6 cm/s**, noutra fase. O teto TCP
continua em 50 cm/s.

![Velocidade e aceleração da referência](speed-and-acceleration.png)

Planeamento dentro de 0,64 rad/s, 1 rad/s² e jerk 20 rad/s³. Uma nova dinâmica
passou; ver [métricas](simulation-metrics.json). A geometria aprovada foi mantida.
A solução numérica anterior foi reutilizada e novamente auditada para não
repetir a otimização desnecessariamente; o SHA do checkpoint fica no relatório.

[Referência versus velocidades efetivas do modelo](../../../results/analysis/20261111-positive-acceleration/speed-and-acceleration.png).
O perfil de [7,67 s](../20261111-accelerating-nominal-v3/README.md) é mais rápido,
mas exige limites articulares superiores aos da configuração física guardada.

Este é o candidato por defeito. O modo servo preserva a sua tabela temporal;
a fila Windows determina outra temporização no controlador e precisa de uma
revisão própria, incluindo aceleração tangencial positiva. Nenhum foi aprovado
fisicamente. O [guia da bancada](../../../ENSAIO_20261112.md) contém os comandos.
