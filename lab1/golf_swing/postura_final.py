"""Preferência terminal, em graus; não é uma sequência de poses a reproduzir.

Depois do impacto, os motores recuperam uma pega com cotovelos fletidos e
antebraços desenrolados. A dinâmica inversa pode afastar-se destes ângulos
para respeitar contactos, limites, equilíbrio e a união das duas mãos ao taco.
"""

POSTURA_FINAL = {
    "ombro_esq_pitch": 110,
    "ombro_esq_roll": 25,
    "ombro_esq_axial": 0,
    "cotovelo_esq": 125,
    "pronacao_esq": -70,
    "pulso_esq_flex": -25,
    "pulso_esq_desvio": 25,
    "ombro_dir_pitch": 128,
    "ombro_dir_roll": -40,
    "ombro_dir_axial": 50,
    "cotovelo_dir": 100,
    "pronacao_dir": 60,
    "pulso_dir_flex": -50,
    "pulso_dir_desvio": 0,
}
