# Lab 3 — Trajectory estimation using IMU

Robotics, MEEC, IST · Grupo 18 · Francisco Mariquitos e Raquel Barroso.

Estimação de inclinação, atitude e trajetória com a Grove ICM20600 e Arduino Uno. O código corresponde às Tasks 1–6 do relatório final. As gravações originais em `data/raw/` e as experiências do cubo em `data/new/` usam calibrações específicas de cada sessão. Os CSV guardam tempo em µs, aceleração específica em mg e velocidade angular em °/s.

## Calibração e ensaios experimentais

| Verificação da horizontalidade com nível digital | Movimento do cubo com a IMU |
| :---: | :---: |
| <img src="media/cube_phone_level.gif" width="260" alt="Telemóvel colocado sobre o cubo de calibração, a verificar o nível"> | <img src="media/cube_motion.gif" width="260" alt="Movimento do cubo com a IMU ligada ao Arduino"> |

## Organização

```mermaid
flowchart TD
    A[Arduino / CSV] --> B[Calibração e conversão SI]
    B --> C[Inclinómetro e Butterworth 2 Hz]
    B --> D[Integração giroscópica direta]
    B --> E[CI e ESKF6]
    E --> F[Gestos e aceleração no referencial local]
    F --> G[Métodos A, B e C]
    B --> H[Validação de calibração e PSD de Welch]
```

| Local | Função |
| --- | --- |
| `arduino/` | Firmware de aquisição a aproximadamente 100 Hz |
| `src/imu.py` | Leitura dos CSV, calibração, unidades e timestamps |
| `src/attitude.py` | Inclinómetro, Butterworth, integração giroscópica, CI e ESKF6 |
| `src/trajectory.py` | Aceleração no referencial local, integração e correção de velocidade |
| `src/acquire.py` | Aquisição pela porta série e gravação do CSV |
| `src/calibrate.py` | Cálculo e verificação da calibração original |
| `src/tasks.py` | Análise individual de CSV e apresentação de resultados |
| `validation/` | Reprodução das experiências e figuras do relatório |

`src/` reúne os algoritmos e os comandos de execução. Os módulos `imu.py`, `attitude.py` e `trajectory.py` contêm as funções científicas reutilizadas nos restantes módulos e em `validation/`. Os módulos `acquire.py`, `calibrate.py` e `tasks.py` tratam da interação com o utilizador e dos ficheiros.

## Instalação e reprodução

Em Linux/WSL, na raiz do laboratório:

```bash
python3 -m venv .venv
source .venv/bin/activate
python -m pip install -r requirements.txt
export OPENBLAS_NUM_THREADS=1
export MPLBACKEND=Agg
```

O ponto de entrada é `lab.py`. Para reproduzir os resultados do relatório:

```bash
python lab.py calibrate --verify
python lab.py evaluate core cube
python lab.py evaluate core spectral
python lab.py evaluate core final
```

A verificação de calibração compara os parâmetros calculados com o JSON original. O estudo do cubo recalcula o JSON da sessão do cubo e as métricas de validação. O estudo espectral utiliza as 41 gravações físicas. A avaliação final regenera as restantes tarefas. Os comandos `lab.py task 2` a `lab.py task 6` permitem executar uma tarefa individual. `python lab.py evaluate offline trajectory` regenera apenas A, B e C nos ensaios do cubo. Os comandos de avaliação final e espectral aceitam `--output-dir`.

Para analisar um único CSV:

```bash
python lab.py task 3 data/raw/07_roll_plus_30.csv
python lab.py task 4 data/raw/07_roll_plus_30.csv
python lab.py task 5 data/raw/07_roll_plus_30.csv --filter ci
python lab.py task 6 data/raw/11_wave.csv
```

A Task 3 permite `--filter none`; a Task 5 usa ESKF por defeito, e `--filter ci --ci-weight 0.8` seleciona CI. A Task 6 apresenta ambos. Para um CSV da sessão do cubo, indica `--calibration data/processed/calibration_cube.json`.

Aquisição em Windows com a porta efetiva do Arduino:

```powershell
python lab.py acquire --port COM3 --duration 10 --output data/new/test_record.csv
python lab.py evaluate core check data/new/test_record.csv --static
```

## Configurações do relatório

- **Task 2.** Calibração diagonal, comparação com matriz completa e validação independente. Os ganhos giroscópicos experimentais são calculados pelas rotações do cubo, retendo-se os ganhos nominais unitários.
- **Task 3.** PSD de Welch, grelha espectral e minimax de retenção de ruído/distorção. Para a demonstração quase-estática, primeira ordem a 2 Hz causal e offline. Os candidatos espectrais gerais são 10/20 Hz no acelerómetro e 4/10 Hz no giroscópio.
- **Task 4.** Integração das velocidades angulares calibradas diretamente a partir da identidade.
- **Task 5.** CI com peso giroscópico 0,8 e ESKF6 Adaptive/Rest, com medições calibradas. A validação angular usa cinco cenários simulados e três sementes por cenário.
- **Task 6.** Método A (integração direta), B (velocidade nula nas pausas sustentadas pelo protocolo) e C (correção offline entre pausas). Os métodos partilham a atitude ESKF e a calibração do cubo.

Os comandos de avaliação geram os resultados em `results/`. As métricas da comparação dos modelos de calibração e da validação leave-one-recording-out do giroscópio ficam em `results/cube_calibration/report_metrics.json`.

