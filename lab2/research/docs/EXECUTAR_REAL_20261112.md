# Executar a baseline e testar um candidato

## Baseline real

Selecionar **Real** no Studio e executar na pasta `entrega`:

```powershell
powershell -NoProfile -ExecutionPolicy Bypass -File .\executar.ps1 -Perfil baseline -Acao real
```

É a fila rápida de geometria original, executada quatro vezes em 11,22–11,38 s.
O comando prepara Ready apenas com fila vazia e sem falhas, valida a aproximação
desde a pose atual e executa o swing sem pedir MOVE. Inicia movimento físico.
Mantém teto TCP de 50 cm/s, aceitação articular de 180°/s e verificações de contactos,
falhas e configuração. Os 20 s internos são a grelha de preparação, não a duração
imposta do swing. Os tempos medidos não são uma garantia de repetibilidade.

## Candidato V3

Melhorou o downswing no Docker, mas ainda trava. Não foi ensaiado no real.
A revisão no controlador atribuído está pendente porque já não estamos ligados a ele.
Ao voltar ao laboratório, selecionar **Sim** e obter a revisão desta fila:

```powershell
powershell -NoProfile -ExecutionPolicy Bypass -File .\executar.ps1 -Perfil candidato -Acao sim
```

Só uma captura que passe atualiza a revisão. Depois selecionar **Real**:

```powershell
powershell -NoProfile -ExecutionPolicy Bypass -File .\executar.ps1 -Perfil candidato -Acao real
```

Sem revisão correspondente, o comando real recusa iniciar. O programa nunca troca
Real/Sim automaticamente. A baseline mantém a configuração original; o candidato
usa configuração separada, com aceleração de comando até 12 rad/s², verificada
contra os limites atuais do controlador antes de executar.

## Resultados

- `AFINACAO_DOWNSWING.md`: vídeos, gráficos e comparação dos seis candidatos.
- `results/physical/workflow/`: ensaios novos com JSON e JSONL próprios.
- `results/physical/baseline-20261112-rapida/`: baseline congelada, gráfico, CSV e hashes.
- `results/docker/20261112/`: capturas e tentativas Docker, incluindo falhas.
- `config/workflow.json`: seleção exata dos perfis, configuração e revisão.
- `archive/README.md`: índice dos ZIPs do código histórico.

A política dos picos virtuais preserva os valores brutos: até 20 ms seguidos e até
5% do tempo acima do teto são tratados como transientes do alvo Sim. São convenções
de análise do projeto, não tolerâncias publicadas pelo fabricante. Esta exceção
não se aplica a feedback físico. A desaceleração fica registada como diagnóstico
nos ensaios autorizados pelo utilizador.
