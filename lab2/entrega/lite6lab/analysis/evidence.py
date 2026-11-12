r"""
Read exact historical high_open regression data, clearly separate from approval.

Notas de leitura (PT)
Leitura de evidência histórica com verificação SHA-256. O swing high_open e os respetivos
registos são uma referência anterior; não demonstram que o swing atual tenha sido executado
fisicamente. Os dados são lidos do ZIP sem extrair nem substituir os originais.
"""
import hashlib
import io
import json
from pathlib import Path
import zipfile

import numpy as np

from ..paths import LAB

BUNDLE = LAB.parent/'research/legacy/experiments-layout/historical.zip'


def read_bytes(name):
    r"""
    Notas de leitura (PT)
    Lê um membro do arquivo e verifica o seu SHA-256 antes de o usar. Não extrai o ZIP sobre
    ficheiros existentes nem ignora uma divergência de integridade.
    """
    with zipfile.ZipFile(BUNDLE) as bundle:
        expected = json.loads(bundle.read('manifest.json'))['files'][name]
        value = bundle.read(name)
    if hashlib.sha256(value).hexdigest() != expected:
        raise ValueError('Report evidence integrity check failed: '+name)
    return value


def read_json(name):
    r"""
    Notas de leitura (PT)
    Descodifica JSON apenas depois da verificação de integridade do membro. Os nomes dos campos
    e a proveniência histórica mantêm-se como no arquivo original.
    """
    return json.loads(read_bytes(name))


def load_final():
    r"""
    Original high_open reference for baseline comparisons and commissioning.

    Notas de leitura (PT)
    Carrega os parâmetros e a sequência de juntas high_open do arquivo histórico. Serve
    comparação e regressões anteriores; a seleção atual é carregada por selected_reference e não por
    esta função.
    """
    from ..swing.arm_swing import load_swing
    from ..core.trajectory import JointPlan
    swing = load_swing(read_json('results/final/parameters.json'))
    with np.load(io.BytesIO(read_bytes('results/final/joint_plan.npz'))) as arrays:
        plan = JointPlan(arrays['t'], arrays['q'])
    return swing, plan


def verify_bundle():
    r"""
    Notas de leitura (PT)
    Confirma o checksum externo e os hashes de todos os membros manifestados do bundle. Devolve
    a quantidade de ficheiros verificados, sem inferir validade física a partir da integridade
    dos bytes.
    """
    expected = BUNDLE.with_suffix('.zip.sha256').read_text().split()[0]
    if hashlib.sha256(BUNDLE.read_bytes()).hexdigest() != expected:
        raise ValueError('Report ZIP differs from its published checksum')
    with zipfile.ZipFile(BUNDLE) as bundle:
        manifest = json.loads(bundle.read('manifest.json'))
        assert bundle.testzip() is None
        for name, expected in manifest['files'].items():
            assert hashlib.sha256(bundle.read(name)).hexdigest() == expected, name
    return len(manifest['files'])
