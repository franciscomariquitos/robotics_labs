# Golfista v10 — swing dinâmico

Versão corrigida a partir do projeto recebido com `simular_v9.py`.
O ponto de entrada desta versão é **`simular_v10.py`**. Não executar os scripts
antigos para testar estas alterações. O ZIP recebido foi preservado, sem alterações,
em `original_recebido.zip`, ao lado desta pasta.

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

Ensaio nominal: MuJoCo 3.13.0, 60 segundos simulados, modelo com malhas visuais.
Os valores completos estão em `nominal_final.json`.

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

### Repetir os testes

```bash
python3 simular_v10.py --testar --duracao 20
python3 verificar.py --visual --segundos 60 --saida meu_teste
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
Para voltar a produzir estes ficheiros: `python3 renderizar.py`.
O renderizador usa EGL por omissão; pode selecionar-se outro backend compatível
através de `MUJOCO_GL`.

O controlador resolve um problema de otimização 250 vezes por segundo simulado.
Nesta máquina, o teste nominal de 60 s demorou cerca de 160 s. A janela pode,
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
- `controle_corpo.py`: dinâmica inversa e restrições de equilíbrio/pega.
- `rotacoes.py`: operações de rotação.
- `golfista.xml`: modelo com aparência humana.
- `golfista_fisica.xml`: modelo sem as malhas visuais, para diagnóstico.
- `verificar.py`, `testar_integridade.py`: testes reproduzíveis.
- `calibrar_contacto.py`, `calibracao.json`: ensaio isolado do impacto.
- `nominal_final.npz`: estados medidos para inspeção, não usados pelo controlador.
- `assets/`: recursos e licenças MakeHuman preservados do projeto recebido.

Não foi feito qualquer push para o GitHub nesta entrega.
