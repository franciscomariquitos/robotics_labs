# Controlador Docker — swing selecionado, 11/11/2026

Medições reais do SDK 1.18.4 contra `uf_software`/`127.0.0.1`, Lite 6 tipo 9,
firmware `6,9, ,XX0000,v2.4.0`. Não são medições do robô físico.

- IK: 210/210 soluções; reconstrução com DH independente; um salto de ramo.
- Swing: 265 comandos, execução completa, pose final confirmada, 3 473 amostras.
- Duração medida: 64,306 s para referência de 25 s.
- Auditoria: geometria/limites/contactos passaram; duração, cobertura temporal,
  fluidez agregada e aceleração por diferenças finitas reprovaram.
- Execução física: pendente; esta evidência não é uma revisão física aceite.

[Procedimento, critérios e resultados detalhados](../../../docs/DOCKER_STUDIO.md).

`manifest.json` identifica os hashes dos registos completos conservados localmente
em `results/docker/20261111/` e dos ficheiros compactos desta pasta. Os dados
físicos históricos, incluindo os 208 pedidos anteriores, permanecem separados.

Para o Overleaf, copiar `ik-metrics.tex`, `comparison.tex`, `ik-errors.png`,
`ik-joints.png`, `comparison.png` e `paths.png`. As tabelas são fragmentos
`\input{...}`; os gráficos podem ser incluídos em figuras. Escrever explicitamente
que o controlador é virtual, que os erros cartesianos são reconstruções FK e
que o alinhamento pela fase remove diferenças de tempo. O relatório académico
original e o seu PDF não foram substituídos.
