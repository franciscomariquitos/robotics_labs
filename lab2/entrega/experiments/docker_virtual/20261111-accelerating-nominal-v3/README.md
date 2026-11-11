# Perfil rápido com aceleração positiva — condicional

**7,6668 s**, pico TCP na dinâmica **48,5975 cm/s**, abaixo do teto de 50 cm/s.
Esse pico refere-se ao ponto nominal da ferramenta; a flange atingiu
40,7443 cm/s na mesma dinâmica. O executor verifica ambos os pontos.
No downswing, a referência cresce de **10,3089 para 41,4866 cm/s**: aceleração
tangencial mínima 0,08198 m/s². A auditoria independente das velocidades
efetivas do modelo a 500 Hz também encontrou aceleração positiva em todas as
amostras da fase, mínimo 0,07062 m/s², sem filtragem.

![Velocidade e aceleração da referência](speed-and-acceleration.png)

[Comparação com a dinâmica efetiva](../../../results/analysis/20261111-positive-acceleration/speed-and-acceleration.png)
e [métricas da dinâmica](simulation-metrics.json).

Preserva a geometria aprovada. O otimizador usa velocidade de parâmetro ao
quadrado: aceleração articular e aceleração tangencial tornam-se restrições
lineares; o jerk é limitado separadamente. Não limita artificialmente todo o
swing à rapidez na bola e não impõe aceleração zero na passagem.

Planeamento: joint speed π rad/s, aceleração 4 rad/s², jerk 40 rad/s³,
TCP 0,5 m/s. A dinâmica apresentou pico articular 1,67054 rad/s, aceleração
amostrada 3,89864 rad/s², erro TCP máximo 0,4971 mm, folga 8,1797 mm e zero
contactos. A aceleração instantânea do modelo foi 19,5876 rad/s²; o critério
separado deste estudo era 20 rad/s². Não confundir esse valor instantâneo com
o teto de 4 rad/s² da referência/amostragem nem com uma medição de motores.

**A configuração física guardada de 0,64 rad/s e 1 rad/s² não suporta este
perfil.** O executor recusa a incompatibilidade antes de ligar. A admissão de
intervalos nominais no caminho Linux não configura o controlador: mantém a
confirmação dos valores reais, reduced mode, operador, runtime RT e revisão
nativa da tabela exata. Sem esses requisitos não há execução física autorizada.

O máximo global de rapidez pode acontecer fora do downswing. Nesta fase
específica, a rapidez cresce continuamente; não se afirma máximo na bola nem
ótimo global. Não foi repetido este movimento no Docker nem no robô real.

`manifest.json` conserva hashes e o código original em `code-at-capture`.
O [guia da bancada](../../../ENSAIO_20261112.md) contém ambas as opções.
