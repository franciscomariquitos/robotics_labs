"""A mesma simulação, com ganhos/velocidades do gesto multiplicados por 1,10.

Partilha as correções anatómicas e o controlo de contacto com a versão normal.
Evita manter duas cópias que acabem por usar regras diferentes para os braços.
"""

from simular import Simulacao as SimulacaoBase, main

FATOR_VELOCIDADE_SWING = 1.10


class Simulacao(SimulacaoBase):
    def __init__(self, visual=True, bola_dx=0.0):
        super().__init__(visual, bola_dx, fator_velocidade=FATOR_VELOCIDADE_SWING)


if __name__ == "__main__":
    main(Simulacao, "simular_mais_rapido.py", "resultado_rapido")
