# Golf Swing - Simulação física do swing de um jogador de golf em MuJoCo

![Animação do swing de golfe](outputs/animacoes/swing.gif)

Desenvolvido em WSL Ubuntu 22.04, utilizando Python 3.10.  
As dependências encontram-se identificadas no ficheiro `requirements.txt`.

## Arquitetura

```mermaid
flowchart TB

    subgraph MODELO["1. MODELO E RECURSOS"]
        XML["golfista.xml"]
        ASSETS["assets/"]
        VIS["aux.py: aplicar_modo"]
    end

    subgraph SIM["2. SIMULAÇÃO E CONTROLO"]
        CMD_RAPIDO["CLI: --fator-velocidade 1.10"]
        MAIN["simular.py"]
        ARC["arco_taco.py"]
        POST["arco_taco.py"]
        ROT["aux.py"]
        PROT["arco_taco.py"]
        CTRL["controlo_corpo.py"]
        MJ["MuJoCo - Motor físico"]
    end

    subgraph TESTES["3. TESTES E MEDIÇÕES"]
        VERIFY["ferramentas/verificar.py"]
        TELE["dados.py"]
        MET["dados.py"]
        PERT["ferramentas/ensaios_perturbacoes.py"]
        DIAG["verificar.py --diagnostico-impacto"]
        INTEG["verificar.py --integridade"]
        CAL["verificar.py --calibrar-contacto"]
    end

    subgraph RESULTADOS["4. DADOS E RESULTADOS"]
        DATA[("outputs/dados/ - JSON, NPZ, CSV")]
        GRAPH["ferramentas/graficos_swing.py"]
        RENDER["ferramentas/renderizar.py"]
        PNG["outputs/graficos/ - PNG 01–06 e 08–15"]
        ANIM["outputs/animacoes/ - GIF e sequência"]
    end

    ASSETS -->|"Skins, malhas e texturas"| XML
    XML -->|"Corpos, massas, juntas e contactos"| MJ
    VIS -->|"Configuração da aparência"| MAIN

    CMD_RAPIDO -->|"Reutiliza simulação com velocidade aumentada"| MAIN
    ARC -->|"Trajetória e aceleração do taco"| MAIN
    POST -->|"Referências da postura final"| MAIN

    ROT -->|"Cálculos de orientação 3D"| CTRL
    POST -->|"Objetivos articulares da finalização"| CTRL
    PROT -->|"Pares de colisão e margens de segurança"| CTRL

    MAIN -->|"Estados e objetivos do movimento"| CTRL
    CTRL -->|"Binários dos 33 motores"| MJ
    MJ -->|"Posições, velocidades e contactos físicos"| MAIN

    VERIFY -->|"Executa o swing e recolhe estados"| MAIN
    VERIFY -->|"Solicita medições físicas"| TELE
    TELE -->|"Séries temporais e dados do impacto"| VERIFY

    VERIFY -->|"Solicita avaliação do swing"| MET
    MET -->|"Métricas e critérios de validação"| VERIFY

    PERT -->|"Aplica forças externas aos GDL"| MAIN
    DIAG -->|"Analisa o impacto e compara comandos"| MAIN
    INTEG -->|"Verifica reinício e repetibilidade"| MAIN
    CAL -->|"Simula um choque isolado"| MJ

    VERIFY -->|"Guarda resultados dos ensaios"| DATA
    PERT -->|"Guarda resultados das perturbações"| DATA
    PERT -->|"Gera gráficos PNG 09 a 15, incluindo trajetórias 3D"| PNG
    DIAG -->|"Guarda medições detalhadas do impacto"| DATA
    CAL -->|"Guarda parâmetros e resultados da calibração"| DATA

    DATA -->|"Fornece séries temporais e métricas"| GRAPH
    GRAPH -->|"Gera sete gráficos PNG: 01–06 e 08"| PNG

    DATA -->|"Fornece os estados físicos gravados"| RENDER
    XML -->|"Carrega modelo e recursos visuais"| RENDER
    VIS -->|"Configura a representação MakeHuman"| RENDER
    RENDER -->|"Produz swing.gif e swing_sequencia.png"| ANIM

    classDef modelo fill:#e8f1ff,stroke:#4775b8,color:#15365c
    classDef simulacao fill:#e8f5ed,stroke:#38875a,color:#184c30
    classDef fisica fill:#d6ecde,stroke:#277645,color:#153e29,stroke-width:2px
    classDef teste fill:#fff0de,stroke:#c58a36,color:#704717
    classDef dados fill:#f1eaff,stroke:#9264be,color:#513477

    class XML,ASSETS,VIS modelo
    class CMD_RAPIDO,MAIN,ARC,POST,ROT,PROT,CTRL simulacao
    class MJ fisica
    class VERIFY,TELE,MET,PERT,DIAG,INTEG,CAL teste
    class DATA,GRAPH,RENDER,PNG,ANIM dados
```

## Conteúdo

- `golfista.xml` — modelo único com corpos físicos e malhas visuais;
- `assets/` — skins, mãos, texturas e licenças estritamente necessárias;
- `ferramentas/` — quatro ferramentas: verificação/diagnóstico, perturbações, gráficos e animação;
- `outputs/dados/` — resultados dos ensaios (formatos JSON, NPZ, CSV);
- `outputs/graficos/` — gráficos em PNG;
- `outputs/animacoes/` — GIF e imagens sequenciais.


## Funcionamento

Todos os comandos devem ser executados dentro da pasta principal.

## Instalar dependências com as versões usadas no trabalho

```bash
python3 -m pip install -r requirements.txt
```

## Executar a simulação

```bash
python3 simular.py               # Humano MakeHuman, velocidade normal
python3 simular.py --fisica      # Mesmo XML, geometrias do MuJoCo
python3 simular.py --estatico    # Inicia em pausa
python3 simular.py --fator-velocidade 1.10   # Variante rápida para comparação de resultados
```

O `golfista.xml` permite visualizar o humano a partir da package MakeHuman ou o corpo com as formas geométricas do MuJoCo (`--fisica` / tecla V).

Teclas: **V** alterna entre modelo humano e geometrias do MuJoCo, **Espaço** pausa, **R** reinicia e **B** segue a bola.

A variante rápida permite comparar os resultados com a simulação normal, mas não cria animações.

## Executar ensaios e obter novos dados

As ferramentas permitem executar simulações automaticamente e guardar os resultados para criar gráficos e analisar o movimento.

**Ensaio normal:**

```bash
python3 ferramentas/verificar.py --segundos 15 --saida validacao_cotovelos
```

Executa o swing normal durante 15 segundos de tempo simulado.
Cria os ficheiros `validacao_cotovelos.json` e `validacao_cotovelos.npz` em `outputs/dados/`.
Estes dados também são utilizados para criar o GIF e as imagens sequenciais.

**Ensaio com velocidade aumentada:**

```bash
python3 ferramentas/verificar.py --fator-velocidade 1.10 --segundos 15 --saida validacao_rapida
```

Executa a variante rápida durante 15 segundos simulados. Permite comparar a velocidade do taco, o instante do impacto e a velocidade da bola com o ensaio normal.

**Ensaios com deslocamento da bola:**

```bash
python3 ferramentas/verificar.py --segundos 15 --desvio 0.005 --saida validacao_desvio_positivo
python3 ferramentas/verificar.py --segundos 15 --desvio -0.005 --saida validacao_desvio_negativo
```

O primeiro teste desloca a bola 5 mm no sentido positivo e o segundo 5 mm no sentido negativo.
Servem para verificar como pequenas alterações da posição da bola afetam o impacto.

**Testes de perturbação dos graus de liberdade:**

```bash

python3 ferramentas/ensaios_perturbacoes.py --trabalhadores 2 --graficos    # Executar os 39 ensaios e gerar os gráficos
python3 ferramentas/ensaios_perturbacoes.py --apenas-graficos               # Regenerar gráficos sem repetir as simulações
python3 ferramentas/ensaios_perturbacoes.py --apenas-3d                     # Apenas os dois gráficos 3D
python3 ferramentas/ensaios_perturbacoes.py --interativo-3d                 # Rodar 3D e premir S para guardar PNG

```

Executa os 39 ensaios (um grau de liberdade de cada vez), com o número de processos definido por `--trabalhadores`.
Permite verificar a estabilidade do movimento, a resposta do controlador e possíveis falhas do otimizador.

**Analisar o impacto entre o taco e a bola:**

```bash
python3 ferramentas/verificar.py --diagnostico-impacto
```

Compara, numa janela de 30 ms após o contacto, a evolução da velocidade do taco com a versão em que os comandos dos motores ficam constantes. Guarda `diagnostico_impacto.json` e `diagnostico_impacto.csv` em `outputs/dados/`.

**Outros testes de validação:**

```bash
python3 ferramentas/verificar.py --integridade        # XML, skins, reinício e repetibilidade (6 s)
python3 ferramentas/verificar.py --calibrar-contacto  # Ensaio isolado de restituição (calibracao.json)
```

O ensaio de calibração compara diferentes parâmetros de contacto
num choque isolado. Não modifica os parâmetros do modelo principal.
Os resultados são guardados em `outputs/dados/calibracao.json`.



Estas opções, juntamente com `--diagnostico-impacto`, substituem os antigos scripts `testar_integridade.py`, `calibrar_contacto.py` e `diagnosticar_impacto.py`, sem alterar os testes.

**Significado dos argumentos:**

| Argumento | Significado |
|---|---|
| `--segundos` | Duração da simulação em segundos simulados |
| `--saida` | Nome dos ficheiros de resultados |
| `--desvio` | Deslocamento da bola em metros |
| `--trabalhadores` | Número de processos usados nos 39 ensaios |
| `--graficos` | Gerar os gráficos das perturbações após os ensaios |
| `--apenas-graficos` | Criar os PNG a partir dos resultados existentes, sem simular |
| `--apenas-3d` | Regenerar apenas as duas trajetórias 3D |
| `--interativo-3d` | Rodar/ampliar as trajetórias 3D; premir S para guardar PNG |
| `--casos-3d` | Escolher os ensaios a comparar nos gráficos 3D |

Se um ensaio for executado novamente com o mesmo nome de saída, os resultados anteriores são substituídos.

## Criar gráficos e animações com os dados dos resultados da simulação

```bash
python3 ferramentas/graficos_swing.py  # Cria sete gráficos gerais em PNG
python3 ferramentas/renderizar.py      # Cria swing.gif e swing_sequencia.png
```

Ambas as ferramentas utilizam os resultados guardados em `outputs/dados/`. Para atualizar os gráficos e as animações, é necessário executar novos ensaios.

Todos os gráficos são guardados em `outputs/graficos/`, exclusivamente em PNG:

| Gráfico | Conteúdo |
|---|---|
| `01_velocidade_tempo.png` | Velocidade do taco e da bola ao longo do tempo |
| `02_impacto.png` | Contacto físico entre o taco e a bola |
| `03_cotovelos_rotacoes.png` | Ângulos dos cotovelos e rotações do corpo |
| `04_equilibrio.png` | Equilíbrio e forças exercidas sobre o solo |
| `05_motores_energia.png` | Binários dos motores e energia |
| `06_trajetoria_raio.png` | Trajetória do taco e raio do arco |
| `08_comparacao_ensaios.png` | Comparação entre os diferentes ensaios |
| `09_perturbacoes_sensibilidade.png` | Casos de maior variação da velocidade da bola |
| `10_perturbacoes_39dof.png` | Resultados e critérios dos 39 GDL |
| `11_perturbacoes_pulso.png` | Binário oscilatório e desvio angular do pulso |
| `12_perturbacoes_velocidades.png` | Comparação de velocidades da cabeça do taco e bola |
| `13_perturbacoes_joelho.png` | Altura da bacia no ensaio do joelho direito |
| `14_perturbacoes_taco_3d.png` | Trajetórias 3D da cabeça do taco |
| `15_perturbacoes_bola_3d.png` | Trajetórias 3D da bola |

O `renderizar.py` cria o GIF e a sequência de imagens em `outputs/animacoes/`, utilizando os dados do ensaio normal.

Os gráficos 09 a 15 são produzidos por `ensaios_perturbacoes.py`. Os ficheiros `perturbacoes_dof.json`, `.npz` e `.csv` ficam em `outputs/dados/`. As figuras 3D podem ser abertas interativamente no WSL para escolher a perspetiva e guardá-la como PNG.

Os testes avaliam o contacto com a bola, a conclusão do swing,
a segurança, a estabilidade final e a viabilidade do controlador.
Uma perturbação pode aumentar ou diminuir a velocidade da bola
sem alterar a classificação de sucesso. A direção e a trajetória
da bola também devem ser consideradas na interpretação dos resultados.


## Dependências/limites

As skins MakeHuman são meramente visuais; a dinâmica deriva dos corpos rígidos, contactos e motores MuJoCo.

Licenças em `assets/FONTES.md`.

<!-- Organização: variante rápida via --fator-velocidade; representação via --visualizacao. -->
