# Afinação do downswing — 12/11/2026

A baseline escolhida mantém a geometria original. Há quatro execuções reais
concluídas dessa fila, entre **11,22 e 11,38 s**. Isto documenta os ensaios observados,
não uma certificação.

## Comparação Docker

São alvos virtuais do controlador. A queda usa mediana de 80 ms apenas para
diagnóstico; os valores brutos são preservados e os picos isolados são avaliados
separadamente. A política virtual não se aplica a feedback físico.

| Versão | Ciclo Docker | Downswing | Queda persistente | Resultado |
|---|---:|---:|---:|---|
| Baseline | 10,49 s | 3,21 s | 19,74 cm/s | Referência, também executada no real |
| V1 | 10,80 s | 3,21 s | 20,01 cm/s | Sem melhoria |
| V2 | 8,61 s | 2,67 s | 16,85 cm/s | Excesso virtual de 70 ms; rejeitada |
| V3 | 9,82 s | 2,62 s | 16,58 cm/s | Melhor compromisso com cobertura e continuidade aprovadas |
| V4, mais pontos | 14,65 s | 6,36 s | 27,96 cm/s | Rejeitada |
| V5, menos pontos | 12,58 s | 1,96 s | 19,67 cm/s | Mais rápida no downswing, mas continuidade, cobertura e tubo reprovados |
| V6 | 9,93 s | 2,74 s | 15,58 cm/s | Cobertura e continuidade reprovadas |

A V3 reduziu a duração do downswing em **18,3%**, aumentou a velocidade média
alvo de **21,6 para 26,3 cm/s** e reduziu a queda persistente em cerca de **16%**.
Passou geometria, margens articulares, velocidade articular, picos isolados,
amostragem e continuidade nessa captura Docker. A separação mínima no modelo
foi 8,18 mm e não houve contactos proibidos.

**Não foi atingido um downswing sem travagem percetível.** A V3 continua experimental.
Falta a revisão no controlador atribuído. A tentativa dessa revisão não enviou
movimento porque o IP não respondeu; o utilizador confirmou que já não estava ligado.

## Vídeos e gráficos

- [Baseline: vídeo Docker](results/analysis/20261112-downswing-videos/baseline/swing.mp4) e [GIF](results/analysis/20261112-downswing-videos/baseline/swing.gif).
- [Candidato V3: vídeo Docker](results/analysis/20261112-downswing-videos/candidato-v3/swing.mp4) e [GIF](results/analysis/20261112-downswing-videos/candidato-v3/swing.gif).
- [Comparação do downswing](results/analysis/20261112-downswing-comparison/downswing-comparison.png) e [PDF](results/analysis/20261112-downswing-comparison/downswing-comparison.pdf).
- [Gráfico completo V3](results/docker/20261112/downswing-tuned-v3-resumed/docker-speed-acceleration.png).
- [Baseline real](results/physical/baseline-20261112-rapida/real-baseline.png).
- [Dados comparativos e hashes](results/analysis/20261112-downswing-comparison/summary.json).

Os vídeos reproduzem os alvos guardados no Docker à velocidade 1x. Não são filmagens
do Studio nem do robô físico. A interpolação serve apenas para visualizar, sem
entrar nas métricas. Cada vídeo tem o seu ficheiro de proveniência.

O comando por defeito continua a executar a baseline. A V3 está preparada como
`candidato` em `config/workflow.json`, com configuração separada e sem reutilizar
uma revisão da baseline. Ver [guia de execução](EXECUTAR_REAL_20261112.md).
