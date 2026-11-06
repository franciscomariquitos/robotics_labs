# Swing aprovado - execucao continua obrigatoria

O arranque atual usa **blending nativo no controlador**, com a fila completa
carregada antes do swing. Nao espera que cada ponto pare. O executor antigo
com paragens serve apenas de ferramenta historica; nao e a solucao deste
requisito e nunca e usado como fallback pelo lancador.

A [trajetoria aprovada](approved/trajectory.json), o seu video e os hashes
permanecem intactos em `approved/`. O preview original dura 11,85 s. Com os
limites fisicos locais guardados, a referencia para o controlador e esticada
uniformemente para **25 s**, mantendo a geometria e as proporcoes das fases.
Isto preserva o ritmo relativo de backswing/downswing; o controlador ainda
calcula as transicoes e os seus tempos reais.

Na raiz `robotics_labs`, em PowerShell:

```powershell
.\lab2\lab.cmd
.\lab2\lab.cmd preview
.\lab2\lab.cmd check --tests
```

O primeiro comando verifica ambiente, modelo e referencia continua sem ligar
ao robo. O lancador usa `lab2/.venv` e funciona com scripts PowerShell bloqueados.

## Preparar o percurso nativo em Studio

A curva MuJoCo nao prova a geometria das transicoes do firmware. Por isso,
primeiro regista a fila continua no modo **Simulate Robot** de Studio, usando
o mesmo controlador, firmware e configuracao que serao usados fisicamente.
O comando abaixo verifica o flag de simulacao e recusa um robo em modo real.
Nao muda esse flag, nao ativa motores e nao altera TCP, carga ou limites.

1. Em Studio, seleciona manualmente Simulate Robot, mode 0 e estado ready.
2. Coloca apenas o robo simulado na pose inicial aprovada, em graus:
   `[11.459373, 13.184262, 28.459724, 0, -35, 0]`. A fila deve estar vazia.
3. Escolhe um nome de ficheiro novo e executa:

```powershell
.\lab2\lab.cmd record-studio --connect --execute --output .\lab2\results\physical\native-review.json
```

A confirmacao e `SIMULATE <serial>`. O programa pausa o controlador ja parado,
carrega os 265 comandos, verifica a fila inteira e retoma uma vez. Regista
juntas/tempos devolvidos pelo controlador e verifica continuidade, limites,
folgas e contactos. Se o firmware nao aceitar a fila pausada, algum comando
falhar, surgirem pausas ou a amostragem for insuficiente, o ensaio e rejeitado.
O JSON e os dados do diario sao preservados para diagnostico.

O Studio neste procedimento usa o controlador real em simulacao. Um Docker
com modelo/firmware/identidade diferentes nao substitui automaticamente essa
revisao. Esta sessao nao ligou a nenhum controlador e ainda nao tem um registo
nativo valido. O comando de captura esta pronto para esse passo no laboratorio.

## Passar ao braco real

Depois de rever o ensaio em Studio, seleciona manualmente o robo real. Confirma
montagem, cabos, obstaculos, garra estreita aberta e vazia, paragem de emergencia
e os valores da configuracao local. A bola continua a ser um alvo virtual.
Prepara mode 0, estado 2, fila vazia e reduced mode nos limites revistos.

```powershell
.\lab2\lab.cmd diagnose --connect
.\lab2\lab.cmd plan --connect --review .\lab2\results\physical\native-review.json
.\lab2\lab.cmd run --connect --execute --review .\lab2\results\physical\native-review.json
```

Diagnostico e plano nao comandam movimento. `run` exige a revisao correspondente
aos comandos, firmware e identidade atuais e a confirmacao `MOVE <serial>`.
A aproximacao e verificada a partir das juntas reais e termina na pose inicial;
so depois comeca o swing continuo. Uma eventual preparacao de J5 pertence a
aproximacao, nunca e uma pausa entre pontos do swing.

O swing inteiro e carregado durante uma pausa criada por esta invocacao.
`set_state(0)` apenas retoma essa pausa, depois de nova verificacao sem falhas;
nao recupera uma pausa, paragem ou erro preexistente. No swing, so o alvo final
tem paragem programada. Falhas descartam a fila com um pedido de stop; nao ha
retry nem fallback para movimentos com paragens. A telemetria tem de passar
o criterio de fluidez; chegar ao ultimo ponto nao basta para marcar sucesso.

O alvo do swing e 25 s. O orcamento de movimento e 45 s, para incluir a
aproximacao sem alterar a fila ja revista. O carregamento parado tem um limite
separado de 10 s. Um `--max-total-s` explicito mais curto e rejeitado se nao
couber; o programa nao aumenta esse valor nem os limites de velocidade.
A duracao nativa e medida, nao imposta exatamente pelo parametro de tempo.
Nao ha regresso automatico depois do final.

[Detalhes, dados de revisao e fontes](docs/CONTINUOUS_EXECUTION.md).
O relatorio e os dados necessarios as comparacoes estao incluidos no repositorio.
Os snapshots completos anteriores ficam no historico Git; duplicacoes e notas
de desenvolvimento foram retiradas da publicacao. Ver [proveniencia](docs/PROVENANCE.md).
