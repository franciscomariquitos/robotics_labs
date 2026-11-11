r"""
JSON output persistence and unique offline filenames.

Notas de leitura (PT)
Persistência comum: JSON estrito e nomes temporais únicos. Escrita exclusiva impede substituir
evidência de uma tentativa anterior; NaN/Inf são rejeitados para não gravar resultados numéricos
inválidos como JSON normal.
"""
from datetime import datetime, timezone
import json
from pathlib import Path

from .paths import LAB


def write_new(path, value):
    r"""
    Notas de leitura (PT)
    Grava JSON estrito num caminho novo (modo x), criando apenas a pasta em falta. Recusa
    sobrescrever evidência e rejeita NaN/Inf durante a serialização.
    """
    path = Path(path)
    path.parent.mkdir(parents=True, exist_ok=True)
    with path.open("x", encoding="utf-8") as stream:
        json.dump(value, stream, indent=2, allow_nan=False)
        stream.write("\n")


def destination(label, suffix=".json"):
    r"""
    Notas de leitura (PT)
    Cria um nome único com timestamp UTC em verification/. É um destino de saída offline e não
    uma referência a uma sessão física já realizada.
    """
    stamp = datetime.now(timezone.utc).strftime("%Y%m%dT%H%M%S-%fZ")
    return LAB / "verification" / f"{label}-{stamp}{suffix}"
