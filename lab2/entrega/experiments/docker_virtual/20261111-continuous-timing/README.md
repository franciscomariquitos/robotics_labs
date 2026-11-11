# Curva contínua: 12,70 s, ensaio virtual de 11/11/2026

[GIF do Docker a 1×](replay/swing.gif) · [MP4](replay/swing.mp4) ·
[comparação de velocidades, incluindo picos brutos](uniformity-complete-range/uniformity.png)

O novo candidato mantém exatamente a geometria `outward_bent_20261106` e muda
apenas o relógio ao longo da curva. A posição, a velocidade e a aceleração são
contínuas. Não há comandos de paragem nos pontos intermédios. Continua a haver
variação de velocidade nas mudanças de direção; não é movimento a velocidade
constante nem uma prova de ótimo global.

| Evidência | Resultado |
|---|---:|
| Duração da referência temporizada | 12,703 s |
| Pico TCP na integração dinâmica MuJoCo | 0,37965 m/s = 37,96 cm/s |
| Pico articular na integração | 0,61444 rad/s |
| Aceleração articular amostrada a 100 Hz na integração | 0,94282 rad/s² |
| Aceleração instantânea do modelo | 4,73441 rad/s², critério do modelo: 6 |
| Erro TCP máximo na integração | 0,2311 mm |
| Folga nominal mínima na integração | 8,1797 mm |
| Contactos proibidos na integração | 0 |
| Comandos efetivamente enviados ao Docker | 1 272 |
| Janela de movimento capturada no Docker | 12,666 s |
| Maior intervalo entre envios em Linux | 18,624 ms |
| Menor intervalo entre envios no ensaio completo 02 | 1,365 ms, inadequado |
| Maior intervalo entre amostras nativas | 10,453 ms |
| Distância TCP à curva densa, com alinhamento geométrico | 0,1582 mm |
| Folga nominal mínima da captura Docker | 8,1796 mm |
| Erro articular final do Docker | 0,0000791 rad, abaixo de 0,005° |

As duas durações têm origens diferentes: a tabela enviada dura 12,703 s; a
captura nativa começa na última amostra estacionária antes do primeiro
deslocamento detetável. O GIF reproduz os alvos efetivamente capturados na
janela de 12,666 s, com interpolação apenas para desenhar a imagem. Não é uma
gravação do ecrã Studio ou dos motores físicos.

## Limites e estado real

O teto TCP é **0,5 m/s**, confirmado no manual Lite6 fornecido, páginas PDF 2 e
49, e na [especificação do fabricante](https://docs.lite6.ufactory.cc/9.technical_specifications.html).
O candidato usa **0,64 rad/s** por junta: o último diagnóstico guardado do
equipamento físico indicava máximo configurado de 0,64577198 rad/s. O manual
admite 180°/s, mas isso não substitui a configuração efetivamente observada.
A aceleração de 1 rad/s² e o jerk de 20 rad/s³ são critérios deste candidato,
não os máximos nominais do fabricante. O diagnóstico físico indicava teto de
aceleração de 20 rad/s². Não se alteraram configurações do equipamento físico.

**A referência e a simulação dinâmica passam os critérios. A execução física
continua por qualificar.** A captura Docker mantém todos os picos brutos:

- Velocidade articular alvo: **0,66881 rad/s**, acima do critério 0,64.
- Aceleração articular alvo: **16,1577 rad/s²**, acima do critério 1.
- TCP por diferenças finitas das posições: **0,93609 m/s**, acima de 0,5.
- Velocidade e aceleração articulares por diferenças finitas também reprovam.

Estes campos são alvos do controlador virtual. Não são medições dos motores
reais. A causa dos picos não ficou demonstrada e nenhum filtro os tornou
aceitáveis. `docker-audit.json` conserva as reprovações. A imagem pode parecer
fluida e continuar a faltar evidência dinâmica suficiente para a bancada.

A contagem de picos marcados é 5 neste ensaio, contra 3 na versão de 34 s,
usando a mesma mediana de 50 ms e o mesmo limiar. As oscilações pequenas
repetidas da cauda do modo 0 são visivelmente reduzidas; a contagem isolada
não mede isso nem demonstra 100% de fluidez. Os dados brutos continuam visíveis
no gráfico, com uma escala que inclui todos os máximos.

## O que mudou na execução

O modo 0 recebe segmentos e raios de blending: o firmware escolhe o relógio de
cada segmento. A nova curva envia amostras temporizadas de uma única curva em
**modo 1**, a cerca de 100 Hz, a partir de Python/Linux dentro do Docker. Não
depende do relógio do Windows para enviar cada ponto. O executor é restrito ao
loopback interno de um contentor previamente verificado e recusa um robô físico.
Conserva simulação, payload, TCP, calibração e motores; muda o modo virtual
para 1 durante o ensaio e repõe 0 no fim.

A [documentação de servo do fabricante](https://docs.supportarticle.ufactory.cc/support_articles/developer/ufactory-servo-mode-guide.html)
recomenda Linux PREEMPT_RT, rede direta e envio a 50–200 Hz. Os argumentos
`speed` e `mvacc` de `set_servo_angle_j` são reservados e não limitam o
movimento: os limites devem ser respeitados pela trajetória e pela configuração
verificada. O Linux do Docker usado aqui **não ficou qualificado em tempo real**.
Este executor não foi adicionado ao comando de execução física.

**Verificação de repetibilidade:** o ensaio completo 02 continha um intervalo
de 1,365 ms entre envios após uma resposta lenta. A barreira foi corrigida para
exigir sempre 5–20 ms entre envios. O ensaio 03, já com essa barreira, foi
**abortado após 9 envios por atraso superior a 10 ms**, antes do alvo seguinte.
Não houve uma segunda execução completa qualificada com a barreira atual.
O braço virtual foi depois reposto automaticamente no address por uma
aproximação lenta auditada, em modo 0 e standby. `c2-servo-100hz-03` conserva
a falha e os registos da reposição. Isto impede tratar a captura 02 como
garantia de repetibilidade, mesmo para o Docker.

Para a bancada, a tarefa pendente é validar um executor temporal e a medição
real no equipamento atribuído, mantendo esta curva e estes ficheiros como
candidato. Repetir a mesma simulação geométrica não substitui essa validação.
Não existe ainda uma ordem física de 12,70 s aprovada para copiar e executar.

## Ficheiros e reprodução

- `retiming.json`: relógio da curva, limites e validação em 12 018 amostras.
- `trajectory.npz`, `servo-targets.json`: amostras para ensaio, sem autorização física.
- `simulation-metrics.json`, `simulation-motion.npz`: uma integração dinâmica a 500 Hz.
- `docker-audit.json`: geometria e picos brutos da captura nativa.
- `validation.json`: testes de derivadas, limites, barreiras de execução e exportação.
- `evidence-manifest.json`: hashes dos artefactos, capturas e código congelado.
- Captura completa: `results/docker/20261111/c2-servo-100hz-02/`.
- Comparação nova em modo 0, teto TCP corrigido: `tcp500-smooth-adaptive`,
  26,171 s, com revisão dinâmica também reprovada.

O primeiro ensaio servo terminou antes de enviar qualquer alvo por um erro
do SDK ao interpretar o número de série placeholder do Docker. A leitura
explícita do número de série virtual vazio resolveu-o. No segundo ensaio os
1 272 envios terminaram; a exportação inicial exigia uma igualdade de extremo
de 0,000002 rad, inadequada ao resíduo do modo 1. A exportação foi feita depois,
sem novo movimento e sem alterar as amostras, usando os 0,001 rad que o executor
já tinha exigido. As duas tentativas e o diário estão preservados.

PowerShell, dentro de `entrega`, para um novo ensaio apenas Docker:

```powershell
$py = '..\.venv\Scripts\python.exe'
& $py scripts\docker_continuous_servo.py --execute `
  --targets experiments\docker_virtual\20261111-continuous-timing\servo-targets.json `
  --approach-plan results\docker\20261111\tcp500-smooth-adaptive\approach-plan.json `
  --output results\docker\c2-novo-ensaio
```

A aproximação é automática e volta a ser auditada. O comando aceita o extremo
final conhecido ou o address; outra pose exige um plano de aproximação
correspondente. A pasta de saída tem de ser nova.
