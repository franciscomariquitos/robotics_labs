# Frames, TCP e carga — registo obrigatório

O modelo usa um ponto de ferramenta a `[0, 0, 0.0811]` m da flange. Leituras
anteriores do controlador indicaram TCP ativo zero. Estes são referenciais
diferentes, não prova de erro de calibração. Não copiar automaticamente 81,1 mm
para o controlador. A garra estreita, aberta e vazia é a geometria modelada.

Usamos vetores-coluna e `T_A_B` transforma coordenadas de B para A:

```
T_world_tool = T_world_base @ T_base_flange(q) @ T_flange_tool_model
T_world_active = T_world_base @ T_base_flange(q) @ T_flange_tcp_active
```

O ponto virtual permanece a 81,1 mm mesmo com TCP ativo zero. Os pedidos atuais
de IK usam FK independente do XML para criar a pose do TCP ativo ao longo das
mesmas juntas selecionadas. Guardam também a pose original do ponto virtual.
`ik_pose_frame` no JSON regista se a API
espera flange ou TCP ativo; o adaptador converte de acordo com esse valor.
A análise reconstrói com DH nominal tanto o TCP ativo como o ponto virtual.
Nunca utiliza a FK do fabricante como referência de validação independente.

Preencher `config/session_config.local.json` a partir de `config/session_config.template.json`
para aquisição IK. A execução contínua usa outro ficheiro,
`config/fast_session_config.local.json`, baseado no template rápido. Os dois devem
concordar na identidade, frames, carga e geometria de hoje. O primeiro precisa
também de `calibration_id`, `frame_validation_id`, `ik_pose_frame` e
`ik_frame_verified`. IDs devem referir notas/medições reais, não valores fictícios.

Antes de marcar as verificações, registar:

| Campo | Evidência necessária |
| --- | --- |
| IP, serial, firmware completo, axis/device_type | Diagnóstico read-only; Lite 6: 6/9 |
| SDK | `xarm-python-sdk==1.18.4` instalado; não atualizar na bancada |
| `T_world_base` | Origem e eixos da montagem; executor atual exige identidade |
| `T_flange_tcp` | Transformação do TCP ativo; translação em metros; comparar com leitura mm/rad |
| `controller_world_offset_mm_rad` | Leitura seis valores; adaptador exige zero e nunca o repõe |
| `payload_kg`, `payload_cog_mm` | Configuração observada e montagem real confirmadas pelo docente |
| `ik_pose_frame` | Semântica flange/TCP da API/firmware confirmada sem movimento |
| `gripper_variant` | `narrow`, original, aberta, vazia e geometria correspondente |
| Pose, velocidades/aceleração e reduced mode | Juntas lidas agora, limites aprovados e readback |

`Payload = 0 kg` é um valor permitido e pode ser adequado à montagem. A
documentação Studio apresenta-o como valor por defeito. Não presumir uma carga
extra nem corrigir a configuração sem evidência física e aprovação do docente.
Fonte: [Studio — product information](https://docs.ufactory.cc/user_manual/ufactoryStudio/4.live_control.html).

Comparar a pose medida com `DH(q, flange) @ T_flange_tcp` em várias poses
estacionárias previamente autorizadas. Um erro perto de 81,1 mm pode indicar
comparação flange/tool incorreta; não prova que o offset deva ser alterado.
Diferenças pequenas entre DH nominal e XML também existem. O preflight usa
5 mm/2 graus apenas como deteção grosseira de incoerência, não calibração.

TCP/mundo/geometria incompatíveis bloqueiam o ensaio até a cena e o modelo serem
revistos. Não há script que altere automaticamente TCP, payload, reduced mode,
modo do robô, offsets, erros ou avisos.
