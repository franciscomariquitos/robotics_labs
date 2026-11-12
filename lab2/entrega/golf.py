r"""
Compatibility launcher for the single public Lite 6 laboratory CLI.

Notas de leitura (PT)
Ponto de entrada desta versão do laboratório. Encaminha argumentos para a CLI e devolve o código
de saída ao terminal; a importação não liga ao robô.
"""

import sys

from lite6lab.cli.tasks import main


if __name__ == "__main__":
    sys.exit(main())
