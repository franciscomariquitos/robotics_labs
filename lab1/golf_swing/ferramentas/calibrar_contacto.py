"""Ensaio isolado de restituição; não representa o swing nem altera o seu estado."""

import sys
from pathlib import Path
sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from caminhos import ficheiro_dados
import json
from pathlib import Path
import mujoco
import numpy as np


def ensaio(solref):
    # Dois corpos livres, impacto normal centrado, sem gravidade nem relva.
    xml = f'''<mujoco><option timestep=".0005" gravity="0 0 0" integrator="implicitfast"/>
    <worldbody><body><freejoint/><geom name="face" type="box" size=".014 .055 .016" mass=".35"/></body>
    <body pos=".06535 0 0"><freejoint/><geom name="bola" type="sphere" size=".02135" mass=".0459"/></body></worldbody>
    <contact><pair geom1="face" geom2="bola" condim="3" friction=".25 .25 .001 .0001 .0001"
    solref="{solref}" solimp=".95 .99 .001"/></contact></mujoco>'''
    m = mujoco.MjModel.from_xml_string(xml)
    d = mujoco.MjData(m)
    d.qvel[0] = 8.0  # Condição inicial deste ensaio, não um impulso no golfista.
    for _ in range(600):
        mujoco.mj_step(m, d)
    v1, v2 = float(d.qvel[0]), float(d.qvel[6])
    return {"solref": solref, "restituicao": (v2-v1)/8,
            "velocidade_bola_m_s": v2, "velocidade_taco_m_s": v1,
            "fracao_energia_cinetica_final": (.35*v1*v1+.0459*v2*v2)/(.35*64)}


if __name__ == "__main__":
    result = {"timestep_s": .0005, "original": ensaio(".002 .6"),
              "corrigido": ensaio("-1000000 -200")}
    assert 0 < result["corrigido"]["restituicao"] < 1
    assert result["corrigido"]["fracao_energia_cinetica_final"] <= 1.001
    output = json.dumps(result, indent=2, ensure_ascii=False)
    ficheiro_dados("calibracao.json").write_text(output, encoding="utf-8")
    print(output)
