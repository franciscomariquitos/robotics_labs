r"""
Command-line entry points for the laboratory workflow.

Notas de leitura (PT)
Declara o package lite6lab\cli. A importação não estabelece ligação a hardware; as
responsabilidades dos submódulos estão descritas nos seus cabeçalhos.
"""

from .tasks import main

__all__ = ["main"]
