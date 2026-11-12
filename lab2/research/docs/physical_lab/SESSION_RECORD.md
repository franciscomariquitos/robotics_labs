# Folha de uma tentativa — preencher com medições reais

Guardar uma cópia local em `results/physical/<sessao>/`; sem valores fictícios.

- Data/hora e ID da tentativa; operador e autorização do docente.
- Commit académico, hash da trajetória, versão Python e SDK.
- Controlador: IP, serial, firmware completo, axis/device_type, modo real/simulado.
- Rede, acesso exclusivo, rich report; versão Studio.
- Garra/ferramenta/montagem: fotos, dimensões e confirmação da geometria.
- `T_world_base`, world offset, TCP ativo (mm/rad e matriz m/rad).
- Ponto virtual modelo 81,1 mm identificado separadamente.
- Payload/CoG observados; montagem e qualquer massa externa efetivamente presente.
- Semântica IK flange/active_tcp e como foi confirmada; IDs de calibração/frames.
- Juntas iniciais lidas; limites de junta/TCP/aceleração e reduced-mode readback.
- Área/cabos/obstáculos/margens reais; verificação E-stop.
- IK atual: ficheiro, hash, cobertura, falhas/ramos/erros DH.
- Commissioning lento: poses, comando/procedimento, velocidade, resultados.
- Studio trace: ficheiros/hashes, comando/duração/limites exatos e aceitação.
- Plano real: hash, aproximação, pose lida, revisão de margens, autorização.
- Execução: JSONL/CSV, erros/avisos/estado, duração, fluidez, conclusão/falha.
- Vídeo: ficheiro/hash, identificação da tentativa e alinhamento temporal observado.
- Comparação com referência: erros temporais e geométricos, limitações de medição.
- Decisão do docente, anomalias, recuperação e próximos passos.

Nunca promover um registo preliminar ou sintético como ensaio final. Guardar
falhas também; disponibilizar publicamente apenas uma cópia revista/sanitizada.
