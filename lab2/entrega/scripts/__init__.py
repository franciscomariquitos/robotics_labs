"""Operational commands; historical tool imports remain available for regression tests."""
from pathlib import Path

# Research tools share the implementation in entrega; they are not copied into delivery.
_research_tools = Path(__file__).resolve().parents[2] / "research" / "tools"
if _research_tools.is_dir():
    __path__.append(str(_research_tools))
