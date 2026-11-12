# Lite6 — execução e entrega

Este é o único guia atual. O comando de entrada é `executar.ps1`.

| Perfil | Estado |
| --- | --- |
| `baseline` | Quatro execuções reais concluídas, 11,22–11,38 s; trajetória escolhida |
| `candidato` | V3 com captura Sim aceite e dois ensaios reais; um concluído em 10,58 s e um reprovado na fluidez final |

A candidata encurtou o downswing de 3,21 para 2,62 s no Docker. Ainda tem desaceleração visível: o objetivo de eliminar a travagem não está demonstrado. O limite configurado do TCP é **50 cm/s**.

## Executar

Abre PowerShell nesta pasta. Para repetir a baseline, com o Studio em **Real**:

```powershell
powershell -NoProfile -ExecutionPolicy Bypass -File .\executar.ps1 -Perfil baseline -Acao real
```

A captura Sim da candidata atual já está guardada em `config/workflow.json`. Para recapturar após alterações à fila, seleciona **Sim** no Studio:

```powershell
powershell -NoProfile -ExecutionPolicy Bypass -File .\executar.ps1 -Perfil candidato -Acao sim
```

Só depois de a captura terminar com sucesso, seleciona **Real**:

```powershell
powershell -NoProfile -ExecutionPolicy Bypass -File .\executar.ps1 -Perfil candidato -Acao real
```

O comando `real` envia movimento. Mantém a área livre e o botão de emergência acessível. O script verifica a configuração medida e a correspondência entre fila e captura. Não recupera falhas automaticamente. O IP guardado é `192.168.1.158`. Os novos ensaios ficam em `results/physical/workflow/`, com resultado JSON e telemetria JSONL.

## Organização

| Caminho | Conteúdo |
| --- | --- |
| `config/workflow.json` | Associa pacote, configuração e revisão a cada perfil |
| `trajectories/baseline/`, `trajectories/candidato/` | As únicas duas filas ativas; conteúdo verificado por manifesto |
| `lite6lab/` | Código partilhado de cinemática, planeamento, execução e análise |
| `scripts/` | Cinco scripts de preparação, execução e instalação |
| `approved/` | Referência geométrica congelada; necessária ao carregamento |
| `tests/` | Regressões offline, sem comandos ao robô |
| `results/` | Evidência selecionada da baseline e candidata |
| `report/` | Relatório editável e figuras; incorporar os ensaios finais |
| `../research/` | Investigação, afinação, trajetórias antigas e histórico |

## Vídeos, gráficos e relatório

- [Vídeo da baseline](results/analysis/20261112-downswing-videos/baseline/swing.mp4)
- [Vídeo da candidata V3](results/analysis/20261112-downswing-videos/candidato-v3/swing.mp4)
- [Comparação do downswing](results/analysis/20261112-downswing-comparison/downswing-comparison.png)
- [Velocidade e aceleração V3 no Docker](results/docker/20261112/downswing-tuned-v3-resumed/docker-speed-acceleration.png)
- [Gráfico da baseline real](results/physical/baseline-20261112-rapida/real-baseline.png)
- [Resumo numérico e proveniência](results/analysis/20261112-downswing-comparison/summary.json)
- [Relatório editável](report/main.tex)

Os vídeos reconstituem os alvos capturados no Docker; não são filmagens do robô real. Os CSV junto da comparação guardam as séries para o relatório. A mediana de 80 ms é apenas diagnóstico visual; os valores brutos estão preservados. Os caminhos dentro das capturas históricas descrevem a organização na data do ensaio; o mapa das mudanças está em `../research/organization-moves.json`.

## Ambiente e testes

O Python partilhado está em `../.venv`. Para reinstalar, usa `setup_lab.ps1`; as versões estão fixadas em `requirements-lock.txt`. `vendor/` e `verification/` contêm modelos necessários.

```powershell
& ..\.venv\Scripts\python.exe -m unittest discover -s tests -t .
```

As regressões históricas podem importar ferramentas de `../research/tools/`. A execução dos dois perfis usa os scripts locais e `lite6lab`.

## Ensaios reais da candidata — 12/11, 16h

Foram encontrados dois registos reais, com leituras das juntas efetivas. O ensaio iniciado às 16:04:04 terminou com sucesso: swing de **10,5819 s**, verificação de fluidez aceite. O ensaio anterior, iniciado às 16:02:40, chegou ao fim do movimento, mas reprovou a verificação final de fluidez: pausa interior estimada de **0,1946 s**, acima do critério de **0,1500 s**. Conta como tentativa física com dados, não como execução aceite.

[Resumo dos dois ensaios](results/analysis/20261112-candidato-real/summary.json). Na mesma pasta estão os gráficos PNG/PDF e CSV de juntas e estimativas de velocidade/aceleração. As derivadas usam amostras assíncronas no relógio do PC; os picos não certificam velocidades instantâneas no controlador. Os vídeos filmados pelo utilizador ainda não foram localizados no workspace.

A resposta detalhada à **Task 2**, com equações, tabelas, legendas e sugestões de imagens, está em [report/TASK2.md](report/TASK2.md). As novas figuras estão em `report/Images/`.

Para a entrega em Overleaf, descarrega [report/overleaf-task2.zip](report/overleaf-task2.zip): texto inglês e pasta `Images/` atualizados para o impacto central na bola sobre tee. O contacto e a projeção são simulados; as experiências reais foram feitas sem bola.

Num clone novo, repõe os registos de `report/evidence/selected-controller-records.zip` na pasta `entrega`. Copia os perfis `config/baseline.template.json` e `config/candidato.template.json` para os respetivos nomes `.local.json` e verifica a configuração da bancada antes de autorizar movimento. Os templates não transportam a autorização local de operação.

A [Task 3 em inglês](report/task3.tex) explica o SDK, o preload, a monitorização e os dois ensaios reais. [Pacote Overleaf com Tasks 2 e 3](report/overleaf-task2-task3.zip), com figuras em `Images/`.
