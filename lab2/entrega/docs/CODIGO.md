# Como ler o código

Abra esta versão como pasta de trabalho. Os caminhos de entrada são resolvidos
a partir de `lite6lab/paths.py`, não da pasta onde abriu o terminal.
Os comentários/docstrings em português explicam responsabilidades, unidades,
transformações, derivadas e proteções. Os cabeçalhos ingleses originais foram
mantidos; o código de terceiros em `vendor/` não foi reescrito.

## Ordem recomendada

1. `golf.py` encaminha os argumentos para `lite6lab/cli/`.
2. `core/kinematics.py` define DH, FK e Jacobiano independentes.
3. `swing/approved_swing.py` verifica o manifesto e reconstrói a curva escolhida.
4. `simulation/fluidity_preview.py` valida referência, dinâmica e contactos.
5. `robot/continuous_swing.py` prepara e executa a fila protegida, só com opt-in.
6. `analysis/task4.py` analisa IK do fabricante através da FK independente.

Todos estes módulos ficam dentro de `lite6lab/`. Os testes usam fixtures e
controladores falsos: não são registos de uma experiência física.

## Convenções que não podem ser confundidas

- Juntas em radianos; geometria em metros; tempo em segundos.
  Campos SDK sufixados `_mm`/`_deg` têm conversão explícita.
- `T_A_B` transforma vetores-coluna de B para A. O DH é standard:
  Rz(theta) Tz(d) Tx(a) Rx(alpha); a junta i atua sobre z do frame anterior.
- FK da flange e do TCP são resultados distintos. O ponto virtual do modelo
  está a 81,1 mm da flange; isso não prova qual é o TCP ativo no controlador.
- Jacobiano: Jv_i = z_i × (p - o_i), Jw_i = z_i.
  A FK XML independente reproduz a cadeia fixa do modelo, não chama a FK MuJoCo.
- Mudar o relógio exige a regra da cadeia também nas derivadas.
  O swing escolhido não foi substituído por uma interpolação mais simples.

## Responsabilidade das pastas

| Pasta | Conteúdo |
| --- | --- |
| `config/` | Templates, parâmetros do construtor e manifesto/checksums do modelo |
| `approved/` | Referência escolhida, arrays e mídia aprovados |
| `lite6lab/core/` | Matemática e validação genéricas |
| `lite6lab/swing/` | Construção e parametrização temporal das curvas |
| `lite6lab/simulation/` | Cena, integração MuJoCo, métricas e previews |
| `lite6lab/robot/` | Adaptadores SDK, diagnóstico, preflight e execução |
| `lite6lab/analysis/` | Evidência, pedidos IK e análise offline |
| `lite6lab/cli/` | Parsing e encaminhamento dos comandos |
| `scripts/` | Instalação, auditoria e geração de resultados offline |
| `tests/` | Regressões numéricas e proteções com mocks |
| `verification/` | Saídas locais regeneráveis, excluídas do Git |
| `vendor/` | Modelo upstream fixado por hash; não é código próprio |

## Fronteira entre offline e hardware

Importar módulos não liga ao robô. Os comandos por defeito são offline.
Conexão e movimento são escolhas diferentes: consulta IK não é autorização
para mover. O executor verifica identidade, configuração medida, limites,
estado, fila e confirmação do operador. Só pode retomar a pausa que a própria
invocação criou; não limpa falhas nem recupera uma pausa anterior.

As verificações continuam obrigatórias. O ensaio físico definitivo, a revisão
nativa da fila atual e a aquisição IK atual continuam pendentes.

## O que foi simplificado

As configurações deixaram de estar dispersas na raiz. Na versão académica,
`cli/tasks.py` trata das quatro tarefas; `analysis/current_swing.py` trata dos
pedidos/análise da seleção atual; `io.py` centraliza escrita exclusiva de JSON.
Esta divisão evita misturar argumentos de terminal, geometria IK e persistência.
Na versão research mantém-se a interface de investigação original.

Não foram fundidos os construtores de curvas: as camadas fazem parte da
trajetória já verificada e dos testes históricos. O objetivo é simplificar a
navegação sem reduzir a qualidade do swing ou as proteções do SDK.
