# Recursos visuais presentes na versão de entrega

A simulação usa malhas MakeHuman previamente exportadas (`.skn`), dois OBJ das
mãos e quatro texturas PNG. Estes são os **únicos recursos gráficos externos
carregados diretamente por `golfista.xml`**. As primitivas de colisão
continuam definidas no XML.

Os materiais texturizados provêm do pacote [MakeHuman System Assets CC0](https://static.makehumancommunity.org/assets/assetpacks/makehuman_system_assets.html):
- `fontes_makehuman/skins/young_caucasian_male/young_lightskinned_male_diffuse.png` — pele
- `fontes_makehuman/clothes/male_casualsuit06/male_casualsuit06_diffuse.png` — roupa
- `fontes_makehuman/clothes/shoes05/shoes05_diffuse.png` — calçado
- `fontes_makehuman/hair/short04/short04_diffuse.png` — cabelo

Origem: <https://files.makehumancommunity.org/asset_packs/makehuman_system_assets/makehuman_system_assets_cc0.zip>.
Licença CC0 1.0; ver `MakeHuman_LICENSE.ASSETS.md` e `MakeHuman_LICENSE.md`.
Titulares identificados no pacote original: Data Collection AB, Joel Palmius e
Jonas Hauquier. As mãos visuais (`mao_esq.obj`, `mao_dir.obj`) foram geradas
por uma ferramenta procedural do projeto.

## Limpeza efetuada

Foram retirados os arquivos OBJ, MHClO, MHMat, MHSkel, MHW e pesos usados
**apenas para reconstruir** as malhas, assim como geradores de aparência.
Os recursos prontos continuam suficientes para abrir o modelo e renderizar
o humano, mas esta versão compacta **não permite regenerar** as malhas MakeHuman
a partir da fonte. Para isso, conservar o ZIP original.
