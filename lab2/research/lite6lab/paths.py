r"""
Stable project paths shared by all subpackages.

Notas de leitura (PT)
Única localização base usada pelos subpackages desta versão. A raiz é derivada do ficheiro, não
do diretório corrente do terminal. Assim entrega e research podem ser executadas separadamente e
movidas sem misturar ficheiros.
"""

from pathlib import Path


LAB = Path(__file__).resolve().parents[1]

