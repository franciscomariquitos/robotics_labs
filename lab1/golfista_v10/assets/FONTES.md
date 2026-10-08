# Recursos visuais

A pele base, esqueleto e pesos de MakeHuman já pertenciam ao projeto. Os seus
endereços e hashes originais estão em `proveniencia_malha.json`.

Esta revisão acrescenta os recursos seguintes do pacote oficial
[MakeHuman System Assets CC0](https://static.makehumancommunity.org/assets/assetpacks/makehuman_system_assets.html):

| Pasta em `fontes_makehuman/` | Utilização |
| --- | --- |
| `clothes/male_casualsuit06/` | T-shirt e calças, com textura e referências MHClO |
| `clothes/shoes05/` | Sapatos desportivos e meias, com textura |
| `hair/short04/` | Cabelo curto |
| `skins/young_caucasian_male/` | Textura de pele |

Arquivo de origem: <https://files.makehumancommunity.org/asset_packs/makehuman_system_assets/makehuman_system_assets_cc0.zip>.
Os ficheiros de origem foram preservados. Os cabeçalhos identificam a publicação
sob **CC0 1.0 em setembro de 2020**, com Data Collection AB, Joel Palmius e
Jonas Hauquier como titulares à data da publicação. O texto da licença está em
`MakeHuman_LICENSE.ASSETS.md`; `MakeHuman_LICENSE.md` preserva os esclarecimentos
do projeto original.

`proveniencia_aparencia.json` regista os hashes dos recursos incluídos. Não é
necessário descarregar o pacote completo para executar ou reconstruir esta versão.

## Transformações desta revisão

- Conversão de decímetros para metros e adaptação ao esqueleto físico existente.
- Ajuste da roupa pelas referências MHClO, seguida de transferência de pesos.
- Omissão das faces do tronco cobertas pela roupa, incluindo a região dos mamilos.
- Pesos contínuos nos ombros, cintura, meias e articulação do antepé direito.
- Exportação para quatro ficheiros SKN nativos, com UV e ligações aos corpos.
- Mãos procedurais novas, geradas por `gerar_maos.py`, com superfície contínua
  e um canal para o punho do taco. Não são mãos digitalizadas de uma pessoa.

As malhas e texturas são visuais. A física usa as primitivas, massas, inércias,
articulações e contactos documentados nos XML. Os OBJ de sapatos e a textura de
roupa antigos foram mantidos no projeto por histórico, mas `golfista.xml` já não
os carrega.
