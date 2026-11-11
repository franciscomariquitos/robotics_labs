# Dois perfis, reprodução a 1×

- [Compatível com o teto articular guardado — 16,04 s](compativel-16s.mp4).
- [Rápido, condicional — 7,67 s](rapido-7s.mp4).
- [Comparação lado a lado, ambos a 1×](comparacao-1x.mp4).

Os vídeos usam as juntas efetivas guardadas nas duas integrações dinâmicas
MuJoCo já aprovadas. Não foi repetida a física, nem houve ligação a um robô.
As legendas mostram tempo, rapidez do TCP nominal e aceleração tangencial.
O vídeo comparativo mantém a última imagem do rápido depois de terminar.
A duração do ficheiro é arredondada até um fotograma de 30 fps; a reprodução
mantém a escala temporal 1×. A interpolação visual não é usada nas métricas.

O rápido exige aproximadamente 1,67 rad/s (96°/s) nas juntas, abaixo do máximo
nominal de 180°/s das [especificações oficiais](https://docs.lite6.ufactory.cc/9.technical_specifications.html).
Isso torna-o plausível em termos de velocidade nominal, sem demonstrar a sua
execução física. A configuração guardada de 0,64 rad/s não o suporta. Faltam
readback/configuração autorizada, qualificação temporal e revisão nativa no
controlador atribuído. Os vídeos não demonstram esses requisitos.

[Guia da bancada e comandos](../../../ENSAIO_20261112.md).
`provenance.json` identifica os inputs e hashes exatos dos vídeos.
