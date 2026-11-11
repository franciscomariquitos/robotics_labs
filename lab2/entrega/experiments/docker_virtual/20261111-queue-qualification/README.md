# Qualifica??o Docker e prepara??o da bancada

**Aprovados: dois perfis de comissionamento com paragens expl?citas. Os swings cont?nuos r?pidos continuam reprovados; n?o foi atingida a aprova??o completa desses swings.** Nenhuma liga??o ao rob? f?sico foi feita.

| Perfil nativo medido | Dura??o | Downswing | Pico TCP | Pico articular | Pico acelera??o articular | Resultado |
|---|---:|---:|---:|---:|---:|---|
| Comissionamento conservador, 63 segmentos parados | 55,139 s | 17,272 s | 17,732 cm/s | 0,33976 rad/s | 0,50539 rad/s? | **Aprovado no ?mbito de comissionamento** |
| Comissionamento mais r?pido, 63 segmentos parados | 41,276 s | 12,921 s | 23,806 cm/s | 0,45622 rad/s | 0,90680 rad/s? | **Aprovado no ?mbito de comissionamento** |
| Cont?nuo, raio at? 50 mm | 20,109 s | 6,277 s | 42,534 cm/s | 0,88530 rad/s | 111,733 rad/s? | Reprovado |
| Cont?nuo, raio at? 0,5 mm | 35,004 s | 11,170 s | 25,068 cm/s | 0,48033 rad/s | 48,432 rad/s? | Reprovado |

As duas aprova??es mant?m caps nativos de 0,64 rad/s, 1 rad/s? e TCP 0,5 m/s, travagem tangencial at? 0,5 m/s?, folga de 8 mm, margem articular de 5?, aus?ncia de contactos proibidos, endpoints e ordem do percurso. Folga m?nima medida nos dois casos: 8,179 mm. Nenhuma velocidade ou acelera??o bruta foi filtrada ou descartada.

**Pol?tica de feedback distinta e declarada:** no comissionamento parado, o controlador executa segmentos nativos e os pontos n?o dependem de uma transmiss?o servo peri?dica. A captura admite lacunas at? 100 ms, o mesmo teto de observa??o da verifica??o de repouso existente; foram medidos 37,13 e 32,22 ms. Isso n?o qualifica servo de 50?200 Hz nem reduz os limites de movimento. Os ensaios cont?nuos anteriores mant?m a sua pol?tica de 20 ms e os resultados reprovados; n?o foram reetiquetados.

A aprova??o est? na auditoria independente posterior ? captura. O `native_review_passed: false` no resumo de captura indica que o gravador diagn?stico n?o executou a revis?o f?sica legada; n?o deve ser confundido com uma autoriza??o f?sica ou com o resultado posterior `qualification-commissioning.json`.

## Evid?ncia

- [Auditoria conservadora](../../../results/docker/20261111/qualified-queue-stopped-03/qualification-commissioning.json), [captura bruta](../../../results/docker/20261111/qualified-queue-stopped-03/capture.json).
- [Auditoria do comissionamento mais r?pido](../../../results/docker/20261111/qualified-queue-stopped-faster-01/qualification-commissioning.json), [captura bruta](../../../results/docker/20261111/qualified-queue-stopped-faster-01/capture.json).
- [Cont?nuo de raio grande reprovado](../../../results/docker/20261111/qualified-queue-fast-03/qualification.json).
- [Cont?nuo de raio pequeno reprovado](../../../results/docker/20261111/qualified-queue-blend05-fast-01/qualification.json).
- [Matriz atual de perfis](../../../results/lab_day/20261112-queue-package/profiles.json).
- [Guia de bancada](../../../GUIA_AMANHA_20261112.md).

Os planos `native_conservative` e `native_balanced` est?o preparados offline; n?o foram ensaiados no Docker e n?o est?o aprovados. Os perfis C2 de 12,67 / 6,65 s continuam com MuJoCo aprovado e os resultados Docker anteriores preservados. As duas novas aprova??es n?o os substituem.

## CPU, jun??es e comunica??o

O pico articular de 111,7334747 rad/s? repetiu-se com exatamente o mesmo valor ao fixar a thread de interpola??o num n?cleo. Na captura, houve salto de posi??o e de velocidade alvo junto ? jun??o. Isto aponta para o planeamento das jun??es, n?o demonstra que o problema seja apenas CPU. Raio menor reduziu os picos mas tornou o movimento mais lento e n?o o aprovou.

Um PC lento afeta especialmente o servo, que exige envios peri?dicos e chamadas SDK dentro do or?amento. A fila nativa ? pr?-carregada; o controlador f?sico tem CPU pr?pria, mas carregamento/monitoriza??o no PC ainda podem falhar e devem abortar. Docker executa tamb?m o controlador virtual no PC, portanto a carga local afeta mais componentes.

Durante o trabalho o controlador virtual deixou de responder ao handshake. Foram guardados os dados anteriores, reiniciado apenas o contentor local, revalidado o Lite6/Sim e executada uma inicializa??o virtual autom?tica auditada desde a pose de f?brica. N?o foram alterados payload, TCP, limites ou flags de autoriza??o f?sica. A tentativa anterior de criar outro contentor n?o foi executada porque a revis?o autom?tica estava indispon?vel por limite de utiliza??o; n?o foi contornada nem se usou contentor privilegiado.

A captura passou a distinguir timeout de leitura de EOF. Timeout n?o inventa amostras: conserva a lacuna, que continua sujeita ? frescura durante movimento e ? auditoria temporal. EOF, formato inv?lido e timestamps n?o mon?tonos continuam a falhar.

## Prepara??o de software

Os backends Windows e Linux reconhecem o crit?rio expl?cito de travagem suave dos novos candidatos, preservando as regras hist?ricas. Foi corrigida a utiliza??o do rel?gio do candidato pela fila nativa para evitar a desacelera??o artificial para 20 s. Os checks offline de ambos os candidatos passaram, sem nova IK, din?mica ou liga??o ao rob?. Continuam pendentes os limites reais e reduced mode verificados na bancada.

63 testes de regress?o passaram: protocolo/captura, timeouts, limites nativos, preserva??o de picos, regra de travagem, rel?gio do candidato, filas e guardas Docker. As vers?es anteriores dos ficheiros referenciados por evid?ncia hist?rica foram arquivadas antes das altera??es.

As aprova??es Docker pertencem ao controlador virtual v2.4.0 e ?s filas identificadas pelos seus hashes. N?o constituem revis?o do rob? atribu?do v2.7.1, nem autorizam executar fisicamente os perfis reprovados. O guia mant?m essa valida??o separada e obrigat?ria.
