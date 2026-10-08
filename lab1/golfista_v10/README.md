# Golfista v10 — swing dinâmico e aparência humana

Versão corrigida a partir do projeto recebido com `simular_v9.py`.
O ponto de entrada é **`simular_v10.py`**. Esta revisão atualiza a aparência
a partir do commit `b5327b8` do repositório, mantendo os controladores existentes.
As imagens incluídas são renderizações do modelo em MuJoCo.

## Executar no Ubuntu/WSL

Na pasta `golfista_v10`, instalar as dependências e executar:

```bash
python3 -m pip install --user -r requirements.txt
python3 simular_v10.py
```

Requer Python 3.10 ou superior e o suporte gráfico WSL que já usavas com MuJoCo.
Não é necessário criar um ambiente virtual. Mantém `assets/` junto dos ficheiros
XML. Os caminhos dos recursos são resolvidos relativamente aos scripts.

- **Espaço:** pausar/continuar.
- **R:** reiniciar a simulação e o controlador.
- **B:** alternar a câmara entre seguir a bola e deixar de a seguir.
- Fechar a janela termina a execução.
- `python3 simular_v10.py --estatico` abre em pausa.

O comando `python3 -m mujoco.viewer --mjcf=golfista.xml` abre apenas o modelo:
**não executa o controlador do swing**.

Para a variante mais rápida que já existia no projeto:

```bash
python3 simular_v10_mais_rapido.py
```

## Aparência revista

- **Pele e roupa:** textura de pele, cabelo com malha própria, t-shirt e calças
  com geometria e textura. O peito coberto é omitido da pele renderizada;
  os mamilos deixam de aparecer na roupa. Os recursos originais ficam intactos
  para permitir reconstruir as malhas.
- **Ombros:** pose de ligação com braços afastados, transição da clavícula para
  o deltoide e pesos próprios para roupa e pele. A roupa tem folga calculada
  antes de separar as coordenadas de textura, evitando abrir as costuras.
- **Mãos:** superfície contínua entre palma, pulso e dedos, com um canal para
  o punho do taco. Mão esquerda com luva; direita com material de pele.
  A forma é simplificada e fixa em preensão, sem articulações nos dedos.
- **Sapatos:** malhas com sola, atacadores e textura. A biqueira direita dobra
  com o antepé sem a divisão visível da versão anterior; as meias acompanham
  gradualmente a canela.
- **Luz:** iluminação difusa, com sombras projetadas desligadas para evitar
  faixas de auto-sombra do renderizador OpenGL nas superfícies finas.
  `castshadow` só afeta a imagem, não a colisão com o chão.

O visual usa quatro skins nativas de MuJoCo (`.skn`) e duas malhas de mãos.
As skins seguem os corpos físicos e não têm massa nem contactos. Não são uma
animação independente do golfista. Os XML e os programas de preparação incluem
comentários em português sobre referenciais, unidades, pesos, motores e contactos.

### Comparação com a referência enviada

As capturas do vídeo [3D Model swing like a Pro, perfect golf swing](https://www.youtube.com/watch?v=NZZQJzB-hog)
foram usadas para comparar vistas lateral e frontal, preparação, backswing e
finalização. Mostram uma postura inicial mais inclinada e mãos mais altas no topo
e no fim do gesto. A correção da roupa elimina defeitos que confundiam a leitura
dos ombros, mas **não transforma o swing atual numa reprodução desse vídeo**.
Não foi extraída nem imposta uma trajetória do vídeo ao controlador. As capturas
também não fornecem forças, tempos e ângulos 3D suficientes para validar a
biomecânica do nosso modelo.

### Reconstruir os recursos visuais

As malhas já estão incluídas: não é preciso executar estes comandos para simular.
Só para alterar e voltar a gerar os recursos:

```bash
python3 -m pip install --user "scikit-image>=0.20,<0.26"
python3 gerar_maos.py
python3 reconstruir_aparencia.py
python3 testar_integridade.py
```

`scikit-image` é usado apenas para construir as mãos. O intervalo acima permite
continuar em Python 3.10. O gerador da aparência lê a física como referência e
substitui apenas as malhas, texturas e iluminação de `golfista.xml`; conserva os
comentários e não edita os controladores. Recursos, origem e licença CC0 estão
descritos em [`assets/FONTES.md`](assets/FONTES.md).

## O que foi corrigido

1. **Passagem pela relva:** o controlador considera os oito cantos do volume
   de colisão da cabeça do taco e limita a sua aproximação ao chão. A cabeça
   foi afinada para uma geometria de ferro menos volumosa. As colisões com o
   chão continuam ativas; o taco não atravessa o solo por uma exceção artificial.
2. **Impacto:** o contacto anterior dissipava demasiada energia. A nova rigidez
   e amortecimento foram verificadas num ensaio isolado de restituição e no
   swing completo, mantendo o passo físico de 0,5 ms.
3. **Bacia e pernas:** controlo de equilíbrio com base livre, transferência de
   apoio para a esquerda, rotação da bacia, rotação do pé direito e elevação do
   calcanhar. Os pés não estão soldados ao chão.
4. **Braços e pega:** objetivos de orientação menos restritivos durante o impacto,
   limites articulares revistos, pega bilateral e afastamento da cabeça. Na
   finalização, o taco passa para trás da cabeça em vez de ficar preso à orientação
   do impacto. A mão esquerda transporta o taco na árvore cinemática e a mão
   direita fecha a pega através da restrição física `pega_direita`.
5. **Finalização:** a simulação continua a equilibrar o corpo depois de concluir
   o gesto; não congela o estado na última pose.

## Motores, não animação imposta

O controlador escolhe objetivos espaciais por fases: preparar, subir, descer,
acompanhar e finalizar. Usa as posições e velocidades medidas para calcular
acelerações desejadas e um problema de dinâmica inversa com limites de binário,
apoio e pega. O resultado enviado à simulação são **comandos dos motores**.

Não lê uma trajetória humana gravada nem reescreve `qpos`/`qvel` durante o swing.
Não aplica forças externas à bacia, não fixa os pés e não atribui uma velocidade
à bola. A mudança para o acompanhamento depende do contacto real taco–bola;
se falhar o impacto, não inventa um lançamento. As forças de apoio estimadas no
otimizador são variáveis internas: os contactos de MuJoCo produzem as forças reais.

Isto continua a ser um **controlador concebido para este gesto**, com objetivos,
ganhos e uma transição gradual para a postura final. Não é um humano autónomo,
um modelo muscular nem uma técnica de golfe aprendida. O ficheiro `renderizar.py`
reproduz estados já calculados apenas para criar as imagens; não participa na
simulação interativa.

## Resultados medidos

Ensaio repetido nesta revisão: MuJoCo 3.13.0, 60 segundos simulados, modelo com
malhas visuais. Os valores completos estão em `validacao_aparencia.json`.
`nominal_final.json` preserva a medição anterior para comparação.

| Verificação | Resultado nominal |
| --- | ---: |
| Contactos taco–chão | 0 |
| Folga mínima taco–chão | 3,29 mm |
| Contactos configurados com a cabeça | 0 |
| Folga mínima medida à cabeça | 74,5 mm |
| Erro máximo de posição da pega direita | 0,151 mm |
| Velocidade máxima da bola | 7,97 m/s |
| Rotação final da bacia | 48,9° |
| Rotação final do tronco | 85,2° |
| Rotação final do pé direito | 50,4° |
| Altura final do calcanhar direito | 9,0 cm |
| Apoio esquerdo médio nos últimos 2 segundos | 70,9% |
| Avisos MuJoCo / falhas do otimizador | 0 / 0 |

Os ângulos são orientações no referencial do modelo, não amplitudes articulares.
Os relatórios adicionais testam desvios laterais iniciais de ±5 mm da bola.
`aprovado` significa que os critérios explícitos em `verificar.py` passaram;
não é uma certificação de realismo biomecânico.

A variante rápida também passou 15 segundos de simulação: bola a **9,58 m/s**,
sem contactos taco–chão/cabeça e sem avisos ou falhas do otimizador. O relatório
é `validacao_rapida.json`. O teste de integridade compara massas, inércias,
eixos, motores, pega e colisores entre os modelos visual e físico e verifica
os pesos das skins e o reinício determinístico.

### Repetir os testes

```bash
python3 simular_v10.py --testar --duracao 20
python3 verificar.py --visual --segundos 60 --saida meu_teste
python3 verificar.py --arquivo simular_v10_mais_rapido.py --visual --segundos 15 --saida meu_teste_rapido
python3 verificar.py --visual --segundos 15 --desvio 0.005 --saida meu_desvio
python3 testar_integridade.py
python3 calibrar_contacto.py
```

Os testes de swing precisam de pelo menos 12 segundos simulados para avaliar
também a finalização. Devolvem código de saída diferente de zero se reprovarem.
O primeiro grava `resultado.json` e `resultado.npz`; não substitui o registo nominal.
`calibrar_contacto.py` testa dois corpos livres isolados, sem gravidade nem chão:
é uma verificação numérica do contacto, não uma validação de materiais reais.

## Pré-visualização e desempenho

Abrir `swing.gif` para ver os primeiros seis segundos à velocidade do tempo
simulado; `sequencia.png` inclui também a postura aos 60 segundos.
`detalhes.png` mostra mãos, ombros e sapatos em aproximação.
`comparacao.png` compara a revisão com o modelo do commit `b5327b8`, usando
os mesmos estados físicos, câmaras e iluminação.
Para voltar a produzir a animação e a sequência:
`python3 renderizar.py --registo validacao_aparencia.npz`.
O renderizador usa EGL por omissão; pode selecionar-se outro backend compatível
através de `MUJOCO_GL`.

O controlador resolve um problema de otimização 250 vezes por segundo simulado.
Nesta máquina, o novo teste de 60 s demorou cerca de 94 s. A janela pode,
portanto, avançar mais devagar do que o tempo real. A RTX ajuda a desenhar as
malhas, mas este controlador e a física correm no CPU. O programa não salta passos
nem acelera artificialmente a bola para disfarçar essa diferença.

## Limites conhecidos e honestos

- É um swing moderado: aproximadamente 5,8 m/s no taco no contacto, não um drive
  profissional. Não confundir a melhoria do impacto com velocidades profissionais.
- A finalização aproxima-se da referência, mas o joelho esquerdo ainda fica
  fletido e a bacia continua a fazer pequenos ajustes de equilíbrio. Não é uma
  reprodução exata da fotografia nem movimento validado por captura humana.
- As malhas tornam a aparência humana; a física continua a usar corpos rígidos,
  volumes de colisão simplificados, articulações e motores, não músculos/tecidos.
- A roupa usa deformação por pesos, sem simulação de tecido. Em aproximações
  extremas ainda se distinguem as simplificações das mãos e dos ombros; não é
  uma digitalização fotorrealista nem uma garantia de ausência de interpenetrações
  em qualquer pose possível.
- O solo é um plano com atrito, não relva deformável. O voo da bola não inclui
  aerodinâmica de uma bola de golfe; a distância final não deve ser usada como
  previsão real. A bola e o taco interagem fisicamente, sem impulso programado.
- Os testes cobrem esta configuração e pequenos desvios da bola; não garantem
  estabilidade para poses, massas ou ganhos arbitrários. As verificações de
  colisão não são uma auditoria de todas as possíveis interpenetrações da malha.
- Testado aqui em Linux/Python 3.12; a interface interativa deve ser confirmada
  no teu WSL/Python 3.10. As dependências declaradas suportam Python 3.10.

## Organização

- `simular_v10.py`: fases, objetivos, motores e janela.
- `simular_v10_mais_rapido.py`: variante rápida; `--testar` testa agora esta
  variante e grava `resultado_rapido.*`, sem substituir o ensaio normal.
- `controle_corpo.py`: dinâmica inversa e restrições de equilíbrio/pega.
- `rotacoes.py`: operações de rotação.
- `golfista.xml`: modelo com aparência humana.
- `golfista_fisica.xml`: modelo sem as malhas visuais, para diagnóstico.
- `reconstruir_aparencia.py`, `gerar_maos.py`: preparação reproduzível das malhas.
- `verificar.py`, `testar_integridade.py`: testes reproduzíveis.
- `calibrar_contacto.py`, `calibracao.json`: ensaio isolado do impacto.
- `nominal_final.npz`: estados medidos para inspeção, não usados pelo controlador.
- `validacao_aparencia.*`, `validacao_rapida.*`: medições desta revisão.
- `assets/`: recursos originais, malhas geradas e licenças MakeHuman.

Não foi feito qualquer push para o GitHub nesta entrega.
