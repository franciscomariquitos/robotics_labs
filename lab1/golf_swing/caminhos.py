"""Recursos junto do código; todos os resultados dentro de outputs/."""
from pathlib import Path

RAIZ = Path(__file__).resolve().parent
OUTPUTS = RAIZ / "outputs"
DADOS = OUTPUTS / "dados"
GRAFICOS = OUTPUTS / "graficos"
ANIMACOES = OUTPUTS / "animacoes"


def preparar_outputs():
    for pasta in (DADOS, GRAFICOS, ANIMACOES):
        pasta.mkdir(parents=True, exist_ok=True)


def ficheiro_dados(nome):
    preparar_outputs()
    caminho = Path(nome)
    return caminho if caminho.is_absolute() else DADOS / caminho
