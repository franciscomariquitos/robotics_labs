# Lite6 — trajetória selecionada

O projeto usa uma única trajetória, em `trajectories/selected/`, para o relatório, a simulação e a execução. O caminho articular e a lei temporal definem o mesmo swing. O manifesto verifica o conteúdo do pacote.

A referência matemática dura **8,347 s**. A captura nativa Sim dura **9,790 s** e o ensaio físico aceite terminou em **10,582 s**; são medidas de etapas diferentes da mesma trajetória. Há dois ensaios físicos registados: um aceite e outro rejeitado pela verificação final de fluidez. Os ensaios reais foram feitos sem bola. O limite configurado do TCP é **50 cm/s**. Os dados físicos ainda mostram variações de velocidade e desaceleração no downswing.

## Executar

Abre PowerShell nesta pasta. Com o Studio em **Real**, para repetir a trajetória:

```powershell
powershell -NoProfile -ExecutionPolicy Bypass -File .\executar.ps1 -Acao real
```

Para adquirir uma captura nativa com o Studio em **Sim**:

```powershell
powershell -NoProfile -ExecutionPolicy Bypass -File .\executar.ps1 -Acao sim
```

A captura correspondente já está identificada em `config/workflow.json`. Uma alteração à fila exige uma captura correspondente. O comando `real` envia movimento e usa a configuração local medida, incluindo TCP, payload e identidade. Os registos novos usam o prefixo `selected-` em `results/physical/workflow/`.

## Código e dados

| Caminho | Função |
| --- | --- |
| `trajectories/selected/` | Única trajetória operacional e respetiva fila de 60 comandos |
| `config/workflow.json` | Seleção, configuração e evidência correspondente |
| `config/selected.local.json` | Configuração da bancada; não publicada |
| `lite6lab/robot/selected_swing.py` | Carregamento da seleção e interface de planeamento |
| `lite6lab/robot/prepared_swing.py` | Reconstrução do caminho, da lei temporal e da fila verificada |
| `lite6lab/robot/continuous_swing.py` | Aproximação, envio e monitorização |
| `trajectories/selected/geometry/` | Parâmetros do caminho articular e manifesto dos construtores/modelos |
| `lite6lab/swing/path_geometry.py` | Reconstrução verificada de `q_g(s)`, parte geométrica da seleção |
| `report/` | Texto inglês, figuras e dados numéricos para a entrega |
| `../research/` | Investigação e histórico, fora da seleção operacional |

Os identificadores escritos nos manifestos e nos registos originais são preservados para manter a integridade da evidência. O nome de compatibilidade `-Perfil candidato` e o argumento Python `--candidate` apontam para a mesma seleção; não representam uma segunda trajetória ativa.

A definição operacional está reunida em `trajectories/selected/`: `geometry/` define o caminho, `retiming.json` define a lei temporal e `native-plan.json` contém a fila. O carregamento usa esses componentes da mesma trajetória. Os vídeos e resultados da antiga construção geométrica ficaram em `../research/archive/geometric-construction/` e não são necessários para carregar a seleção.

## Relatório, imagens e vídeos

- [Task 2](report/task2.tex) e [pacote Overleaf](report/overleaf-task2.zip).
- [Task 3](report/task3.tex) e [pacote Overleaf](report/overleaf-task3.zip).
- [Task 4](report/task4.tex) e [pacote Overleaf](report/overleaf-task4.zip): 510 respostas IK do controlador virtual Docker e reconstrução DH independente.
- [Imagens e gráficos](report/Images/), com caminhos `Images/` no LaTeX.
- [Swing com bola simulada sobre tee](results/analysis/20261112-central-strike/central-strike-reference.mp4).
- [Reprodução das juntas medidas com bola simulada](results/analysis/20261112-central-strike/central-strike-recorded-motion.mp4).
- [Resultados do modelo de contacto](results/analysis/20261112-central-strike/summary.json).
- [Métricas dos ensaios SDK](report/task3_metrics.json).

Os vídeos do modelo não são filmagens do ensaio físico. Força de impacto e velocidade da bola são previsões do modelo, não medições reais. `report/academic.pdf` é uma exportação anterior; compila as fontes atuais no Overleaf.

## Ambiente e verificação offline

O Python partilhado está em `../.venv`. Para reinstalar, usa `setup_lab.ps1`. As versões estão fixadas em `requirements-lock.txt`.

```powershell
& ..\.venv\Scripts\python.exe .\golf.py fk --output .\results\fk.json
& ..\.venv\Scripts\python.exe .\golf.py simulate --verify-only --output .\results\selected-check.json
& ..\.venv\Scripts\python.exe .\golf.py ik --output .\results\ik-requests.json
& ..\.venv\Scripts\python.exe -m unittest discover -s tests -t .
```

Estes comandos não enviam movimento. `simulate` verifica os arrays guardados da seleção e identifica a simulação da bola; não repete a integração dinâmica. `ik` prepara pedidos da mesma trajetória, sem os apresentar como resultados do controlador. Usa nomes novos para os ficheiros de saída.

Num clone novo, extrai `report/evidence/selected-controller-records.zip` para `entrega/`, repõe os modelos com `setup_lab.ps1` e copia `config/selected.template.json` para `config/selected.local.json`. Confirma a configuração da bancada antes de autorizar movimento; o template não transporta a autorização local. Os nomes históricos dentro do ZIP mantêm-se para conservar os hashes dos ensaios.
