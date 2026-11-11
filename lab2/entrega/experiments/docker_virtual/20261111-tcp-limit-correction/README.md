# Correção do limite TCP — 11/11/2026

O Lite6 tem máximo TCP de **500 mm/s = 0,5 m/s = 50 cm/s**. Confirmado nas
páginas 2 e 49 do `Hardware Manual v2.6.2.pdf` fornecido e na
[especificação oficial](https://docs.lite6.ufactory.cc/9.technical_specifications.html).
Os 0,25 m/s usados anteriormente eram uma restrição do projeto; apresentá-los
como limite do robô e rejeitar 0,297 m/s por esse motivo foi um erro.

Foram corrigidos o teto e os defaults dos planeadores rápidos/contínuos, a
configuração Docker, a configuração local e o template. As auditorias futuras
passam a registar explicitamente os limites usados. Configurações que escolham
deliberadamente um limite menor continuam a respeitá-lo. Nenhuma configuração
foi transmitida a um controlador físico.

Retirou-se também a redução extra de aceleração para 35% do limite no perfil
`continuous_smooth_adaptive`: regressou a 60%, dentro do teto articular existente.
Essa redução extra tinha sido introduzida para tentar satisfazer os 0,25 m/s
errados. Não se atribuiu à nova fila uma duração medida sem a executar.

Os sete registos existentes foram reavaliados em [correction.json](correction.json),
sem repetir simulações nem alterar amostras, comandos ou máximos calculados.
Cada resultado liga os dados e a auditoria anterior por SHA-256. Os documentos
originais mantêm os critérios que foram usados na altura; esta pasta corrige
a decisão face ao limite de 0,5 m/s.

Na captura de **34,244 s**, tanto o máximo TCP calculado das velocidades alvo
**0,2973 m/s** como o máximo calculado das diferenças de posição
**0,4794 m/s** passam o critério TCP de 0,5 m/s. As falhas remanescentes são
`sample_gaps`, `joint_speed` e `joint_acceleration`: não se alteraram esses
critérios nem se aprovou automaticamente execução física.

Nas outras capturas, todos os máximos calculados das velocidades alvo também
ficam abaixo de 0,5 m/s. Algumas derivadas das posições continuam acima de
0,5 m/s; a distinção entre essas quantidades é explícita nos resultados.

A mudança do limite pode gerar comandos diferentes num plano novo. Uma
revisão física exige a fila exata e o controlador atribuído; os ficheiros
Docker continuam separados da aprovação física.
