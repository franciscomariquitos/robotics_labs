# Configurações

Todos os caminhos abaixo são relativos à raiz desta versão.

| Ficheiro | Finalidade |
| --- | --- |
| `config/fast_session_config.template.json` | Execução mode 0 com fila contínua |
| `config/session_config.template.json` | Sessão/commissioning do executor anterior |
| `config/hardware_config.template.json` | Identidade, referenciais e aquisição IK |
| `config/swing_tuning.json` | Parâmetros por defeito para construir curvas de estudo |
| `config/swing_finish_controls.json` | Controlos do acabamento da curva |
| `config/model_manifest.json` | Revisão e conteúdo upstream esperado do modelo |
| `config/model_checksums.json` | SHA-256 dos ficheiros locais do modelo |

O launcher usa a seleção congelada em `approved/trajectory.json`, não escolhe
automaticamente um preset de investigação. Alterar um preset não deve substituir
silenciosamente a seleção aprovada.

## Configuração medida da bancada

Copie o template necessário para `config/*.local.json`. Esses ficheiros são
privados e ignorados pelo Git. Não copie a configuração de outro robô.
Campos `REQUIRED`, `null` e confirmações `false` são deliberados: não devem
ser preenchidos por suposição para conseguir passar no preflight.

- Identidade: IP, serial, firmware e versão do SDK.
- Geometria: `T_world_base` e `T_flange_tcp` são matrizes homogéneas 4×4;
  translações em metros. Os campos `controller_*_mm_rad` usam mm/rad.
- Carga: `payload_kg` em kg e `payload_cog_mm` em mm. Zero não significa
  automaticamente um erro; registe o estado real.
- Limites: juntas em rad/s e rad/s², TCP em m/s; escalas são adimensionais.
- Revisões/autorização: têm de corresponder à sessão real e à mesma fila.
  A configuração guardada de uma sessão anterior não autoriza uma nova execução.

JSON não admite comentários; este guia documenta os grupos sem mudar o formato
que os validadores leem. Para calibração, offsets e procedimento supervisionado,
consulte os guias da bancada em `docs/` e `START_HERE.md`.
