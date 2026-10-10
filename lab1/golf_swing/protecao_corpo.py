"""Pares anatómicos usados pelo controlo e pela verificação independente.

As distâncias são entre superfícies físicas, em metros. A pequena folga também
deixa espaço para a roupa, que é visual e não participa na colisão do MuJoCo.
"""


def pares_corpo(m):
    """Não comparar tecidos que estão unidos pela própria articulação do ombro."""
    membros = [
        nome
        for lado in ("esq", "dir")
        for nome in (
            f"protecao_braco_{lado}",
            f"segmento_cotovelo_body_{lado}",
            f"segmento_antebraco_{lado}",
            f"luva_{lado}",
        )
    ]
    return [
        (m.geom(corpo).id, m.geom(membro).id)
        for corpo in ("tronco_geom", "pelvis_geom")
        for membro in membros
    ]


FOLGA_CORPO = 0.018
DISTANCIA_ATIVACAO = 0.16
