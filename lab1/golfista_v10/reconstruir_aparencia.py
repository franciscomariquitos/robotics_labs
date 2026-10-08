"""Reconstrói a aparência humana a partir dos recursos MakeHuman CC0 incluídos.

Este programa é uma ferramenta de preparação: não controla o swing.
As malhas SKN geradas acompanham os corpos de MuJoCo, mas não têm massa,
não criam contactos e não acrescentam articulações ao golfista.
"""

from pathlib import Path
import json
import struct
import xml.etree.ElementTree as ET

import mujoco
import numpy as np
from scipy.spatial.transform import Rotation
from scipy.spatial import cKDTree

P = Path(__file__).resolve().parent
ASSETS = P / "assets"
FONTES = ASSETS / "fontes_makehuman"


def ler_obj(path, grupo=None):
    """Lê posições, UV e triângulos, mantendo separados os índices da textura."""
    vertices, uv, faces, texturas = [], [], [], []
    atual = ""
    for linha in path.read_text().splitlines():
        a = linha.split()
        if not a:
            continue
        if a[0] == "v":
            vertices.append([float(x) for x in a[1:4]])
        elif a[0] == "vt":
            uv.append([float(x) for x in a[1:3]])
        elif a[0] == "g":
            atual = a[1]
        elif a[0] == "f" and (grupo is None or atual == grupo):
            indices = [x.split("/") for x in a[1:]]
            for k in range(1, len(indices) - 1):
                tri = [indices[0], indices[k], indices[k + 1]]
                faces.append([int(x[0]) - 1 for x in tri])
                texturas.append(
                    [int(x[1]) - 1 if len(x) > 1 and x[1] else 0 for x in tri]
                )
    # MakeHuman usa decímetros: Y para cima, Z para a frente.
    v = np.asarray(vertices, dtype=float)[:, [2, 0, 1]] / 10
    return v, np.asarray(uv), np.asarray(faces), np.asarray(texturas)


def pesos_originais(path, n):
    """Associa cada vértice aos ossos da malha original, antes da adaptação."""
    tabela = json.loads(path.read_text())["weights"]
    resultado = {}
    for nome, pares in tabela.items():
        w = np.zeros(n)
        if pares:
            a = np.asarray(pares)
            w[a[:, 0].astype(int)] = a[:, 1]
        resultado[nome] = w
    return resultado


def mascara_roupa(path, n):
    """Oculta a pele coberta pela roupa, segundo a máscara do autor do recurso."""
    texto = path.read_text()
    mask = np.zeros(n, dtype=bool)
    if "delete_verts" not in texto:
        return mask
    tokens = texto.split("delete_verts", 1)[1].split()
    i = 0
    while i < len(tokens):
        if not tokens[i].isdigit():
            i += 1
            continue
        a = int(tokens[i])
        if i + 2 < len(tokens) and tokens[i + 1] == "-":
            mask[a : int(tokens[i + 2]) + 1] = True
            i += 3
        else:
            mask[a] = True
            i += 1
    return mask


def ajustar_proxy(path, base, vertices, pesos=None):
    """Ajusta a peça à anatomia base usando as referências do ficheiro MHClO.

    O OBJ foi desenhado noutro corpo de referência. Cada linha associa um
    vértice da roupa a três vértices humanos e acrescenta uma pequena folga.
    Ignorar esta associação deixa as mangas afastadas dos braços.
    """
    linhas = path.read_text().splitlines()
    escalas = np.ones(3)
    eixo = {"x_scale": 1, "y_scale": 2, "z_scale": 0}
    referencias = []
    vinculos = []
    ativo = False
    for linha in linhas:
        a = linha.split()
        if not a or a[0].startswith("#"):
            continue
        if a[0] in eixo:
            e = eixo[a[0]]
            escalas[e] = abs(base[int(a[1]), e] - base[int(a[2]), e]) / (
                float(a[3]) / 10
            )
        elif a[0] == "verts":
            ativo = True
        elif ativo and a[0].lstrip("-").isdigit():
            if len(a) == 1:
                referencias.append(base[int(a[0])])
                vinculos.append(([int(a[0])], [1.0]))
            elif len(a) == 9:
                ids = np.array(a[:3], dtype=int)
                w = np.array(a[3:6], dtype=float)
                offset = np.array(a[6:9], dtype=float)[[2, 0, 1]] / 10
                referencias.append(w @ base[ids] + offset * escalas)
                vinculos.append((ids, w))
        elif ativo and a[0] == "delete_verts":
            break
    if len(referencias) != len(vertices):
        raise ValueError(f"{path.name}: número de referências diferente do OBJ")
    if pesos is None:
        return np.asarray(referencias)
    # Os auxiliares de vestuário da malha original também têm pesos.
    # Herdá-los conserva a ligação desenhada pelo autor e evita escolher
    # acidentalmente vértices do peito para controlar a manga junto à axila.
    total = np.maximum(sum(pesos.values()), 1e-12)
    novos = {
        nome: np.maximum(
            0, np.array([np.dot(w, p[ids] / total[ids]) for ids, w in vinculos])
        )
        for nome, p in pesos.items()
    }
    return np.asarray(referencias), novos


def guardar_skin(nome, v, uv, faces, faces_uv, pesos, dados):
    """Guarda SKN nativo: vértices, UV, faces e ligações à pose de referência.

    Um vértice na costura da textura pode precisar de duas coordenadas UV.
    Duplicamos apenas esse vértice gráfico; as duas cópias recebem os mesmos
    pesos para não se separarem quando a articulação roda.
    """
    pares = np.stack([faces.ravel(), faces_uv.ravel()], axis=1)
    unicos, inverse = np.unique(pares, axis=0, return_inverse=True)
    ids = unicos[:, 0]
    V = v[ids]
    UV = uv[unicos[:, 1]].copy() if len(uv) else np.zeros((len(ids), 2))
    # OBJ conta V a partir de baixo; a imagem carregada no SKN usa a origem oposta.
    UV[:, 1] = 1 - UV[:, 1]
    F = inverse.reshape(-1, 3)
    ativos = [(b, w[ids]) for b, w in pesos.items() if np.any(w[ids] > 1e-7)]
    total = np.sum([w for _, w in ativos], axis=0)
    if np.any(total < 1e-8):
        raise ValueError(f"{nome}: vértices sem ligação ao esqueleto")
    caminho = ASSETS / (nome + ".skn")
    with caminho.open("wb") as f:
        f.write(struct.pack("<4i", len(V), len(UV), len(F), len(ativos)))
        for a, dtype in [(V, "<f4"), (UV, "<f4"), (F, "<i4")]:
            f.write(np.asarray(a, dtype=dtype).tobytes())
        for body, w in ativos:
            use = np.flatnonzero(w > 1e-7)
            f.write(body.encode().ljust(40, b"\0"))
            f.write(np.asarray(dados.body(body).xpos, dtype="<f4").tobytes())
            f.write(np.asarray(dados.body(body).xquat, dtype="<f4").tobytes())
            f.write(struct.pack("<i", len(use)))
            f.write(np.asarray(use, dtype="<i4").tobytes())
            f.write(np.asarray(w[use] / total[use], dtype="<f4").tobytes())
    return caminho


def main():
    base, uv, faces, faces_uv = ler_obj(ASSETS / "base.obj", "body")
    rig = json.loads((ASSETS / "default.mhskel").read_text())
    weights = pesos_originais(ASSETS / "default_weights.mhw", len(base))
    modelo = mujoco.MjModel.from_xml_path(str(P / "golfista_fisica.xml"))
    dados = mujoco.MjData(modelo)

    # A pose de ligação da malha tem os braços afastados do tronco.
    # Evita construir os ombros já esmagados pela pose de braços para baixo.
    # Estas posições só são usadas para gerar os recursos, nunca durante o swing.
    for lado in ["esq", "dir"]:
        dados.qpos[modelo.joint(f"ombro_{lado}_roll").qposadr[0]] = np.deg2rad(40)
        dados.qpos[modelo.joint(f"cotovelo_{lado}").qposadr[0]] = np.deg2rad(35)
    mujoco.mj_forward(modelo, dados)
    mapas = {}

    def ponto(nome, ponta="head"):
        return base[rig["joints"][rig["bones"][nome][ponta]]].mean(axis=0)

    def segmento(nomes, corpo, a, b, A, B, raio=1):
        u, v = b - a, B - A
        lu, lv = np.linalg.norm(u), np.linalg.norm(v)
        u, v = u / lu, v / lv
        rot = Rotation.align_vectors([v], [u])[0].as_matrix()
        M = rot @ (raio * np.eye(3) + (lv / lu - raio) * np.outer(u, u))
        for nome in nomes:
            mapas[nome] = corpo, M, A - M @ a

    tronco = dados.body("tronco").xpos.copy()
    # As regiões do peito e da clavícula pertencem ao tronco, não à cabeça.
    tronco_M = np.diag([0.90, 0.95, 1.10])
    tronco_T = np.array([-0.0635, 0, 0.8025])
    for nome in rig["bones"]:
        mapas[nome] = "tronco", tronco_M, tronco_T
    for nome in ["root", "pelvis.L", "pelvis.R", "spine05", "spine04"]:
        # A posição de referência é contínua na cintura; só muda o corpo
        # que transporta cada vértice quando a bacia e o tronco rodam.
        mapas[nome] = "pelvis", tronco_M, tronco_T
    faceM = np.diag([0.87, 0.95, 0.95])
    faceT = tronco + [-0.005, 0, 0.59] - faceM @ np.array([0.012, 0, 0.733])
    for nome in rig["bones"]:
        if nome.startswith(
            (
                "head",
                "jaw",
                "eye",
                "levator",
                "oculi",
                "orbicularis",
                "oris",
                "risorius",
                "temporalis",
                "tongue",
                "special",
            )
        ):
            mapas[nome] = "cabeca_body", faceM, faceT
    # O pescoço faz uma transição gradual para a cabeça articulada.
    mapas["neck02"] = "cabeca_body", faceM, faceT
    mapas["neck03"] = "cabeca_body", faceM, faceT
    for lado, s in [("L", "esq"), ("R", "dir")]:
        for prefix, corpo, fim, radial in [
            ("upperarm", "braco_", "cotovelo_body_", 1.04),
            ("lowerarm", "antebraco_", "mao_", 1.00),
            ("upperleg", "coxa_", "canela_", 1.02),
            ("lowerleg", "canela_", "pe_", 1.00),
        ]:
            segmento(
                [prefix + "01." + lado, prefix + "02." + lado],
                corpo + s,
                ponto(prefix + "01." + lado),
                ponto(prefix + "02." + lado, "tail"),
                dados.body(corpo + s).xpos.copy(),
                dados.body(fim + s).xpos.copy(),
                radial,
            )
        # O deltoide deve acompanhar o braço. Prendê-lo todo ao tronco cria
        # uma aba rígida no ombro quando o braço sobe, como na versão anterior.
        mapas["shoulder01." + lado] = mapas["upperarm01." + lado]
        # A zona junto ao cotovelo roda com a flexão, mas não recebe logo toda
        # a pronação do antebraço; evita uma torção concentrada num só anel.
        _, M, t = mapas["lowerarm01." + lado]
        mapas["lowerarm01." + lado] = "cotovelo_body_" + s, M, t
        nomes = [
            n
            for n in rig["bones"]
            if n.endswith("." + lado)
            and n.startswith(("wrist", "finger", "metacarpal"))
        ]
        a = dados.body("mao_" + s).xpos.copy()
        segmento(
            nomes,
            "mao_" + s,
            ponto("wrist." + lado),
            ponto("wrist." + lado, "tail"),
            a,
            a + dados.body("mao_" + s).xmat.reshape(3, 3) @ np.array([0, 0, -0.06]),
            0.8,
        )
        nomes = [
            n
            for n in rig["bones"]
            if n.endswith("." + lado) and n.startswith(("foot", "toe"))
        ]
        a = dados.body("pe_" + s).xpos.copy()
        segmento(
            nomes,
            "pe_" + s,
            ponto("foot." + lado),
            ponto("foot." + lado, "tail"),
            a,
            a + [0.075, 0, -0.035],
            1,
        )

    def adaptar(vertices, pesos):
        out, total = np.zeros_like(vertices), np.zeros(len(vertices))
        corpos = {}
        for nome, w in pesos.items():
            if not np.any(w):
                continue
            corpo, M, t = mapas[nome]
            if nome.startswith("shoulder01."):
                # A clavícula junto ao pescoço acompanha o tronco; o deltoide
                # exterior acompanha o braço. Uma transição contínua evita
                # puxar a gola inteira quando o braço sobe acima do ombro.
                mistura = np.clip((np.abs(vertices[:, 1]) - 0.11) / 0.065, 0, 1)
                mistura = mistura * mistura * (3 - 2 * mistura)
                central = w * (1 - mistura)
                out += central[:, None] * (vertices @ tronco_M.T + tronco_T)
                total += central
                corpos.setdefault("tronco", np.zeros(len(vertices)))
                corpos["tronco"] += central
                w = w * mistura
            out += w[:, None] * (vertices @ M.T + t)
            total += w
            corpos.setdefault(corpo, np.zeros(len(vertices)))
            corpos[corpo] += w
        total = np.maximum(total, 1e-15)
        out /= total[:, None]
        for w in corpos.values():
            w /= total
        return out, corpos

    # A roupa e o cabelo são malhas independentes, com UV fornecido pelos autores.
    fato = FONTES / "clothes/male_casualsuit06/male_casualsuit06"
    sapato = FONTES / "clothes/shoes05/shoes05"
    cabelo = FONTES / "hair/short04/short04"
    ocultar = mascara_roupa(fato.with_suffix(".mhclo"), len(base))
    ocultar |= mascara_roupa(sapato.with_suffix(".mhclo"), len(base))
    out, corpos = adaptar(base, weights)
    # A parte do braço escondida pela manga tem uma pequena folga interior.
    # A redução termina antes do bordo da manga, conservando o braço visível.
    # Isto só ajusta vértices gráficos; os volumes físicos ficam iguais.
    for s in ["esq", "dir"]:
        A = dados.body("braco_" + s).xpos
        B = dados.body("cotovelo_body_" + s).xpos
        u = B - A
        along = (out - A) @ u / np.dot(u, u)
        dist = out - (A + along[:, None] * u)
        taper = np.clip((along - 0.35) / 0.33, 0, 1)
        taper = taper * taper * (3 - 2 * taper)
        peso = corpos.get("braco_" + s, np.zeros(len(base)))
        out -= 0.30 * (1 - taper[:, None]) * peso[:, None] * dist
    # As mãos têm uma malha própria fechada sobre o punho do taco.
    maos = corpos.get("mao_esq", 0) + corpos.get("mao_dir", 0)
    # Manter os braços sob as mangas evita mostrar o interior vazio da roupa.
    bracos = sum(
        corpos.get(n, 0)
        for n in [
            "braco_esq",
            "braco_dir",
            "antebraco_esq",
            "antebraco_dir",
            "cotovelo_body_esq",
            "cotovelo_body_dir",
        ]
    )
    mostrar = ~ocultar | (bracos > 0.45)
    keep = np.all(mostrar[faces], axis=1) & ~np.any(maos[faces] > 0.45, axis=1)
    guardar_skin("pele_realista", out, uv, faces[keep], faces_uv[keep], corpos, dados)

    v, u, f, t = ler_obj(fato.with_suffix(".obj"))
    v = ajustar_proxy(fato.with_suffix(".mhclo"), base, v)
    # Transferir os pesos da superfície já ajustada, sem incluir os vértices
    # auxiliares invisíveis de MakeHuman, que não coincidem com a pele.
    ids_corpo = np.unique(faces)
    dist, ix = cKDTree(base[ids_corpo]).query(v, k=4)
    influencia = 1 / np.maximum(dist, 0.001) ** 2
    influencia /= influencia.sum(axis=1, keepdims=True)
    pw = {n: np.sum(w[ids_corpo[ix]] * influencia, axis=1) for n, w in weights.items()}
    vp, wp = adaptar(v, pw)
    # Folga de 8 mm, calculada ANTES de duplicar os vértices das costuras UV.
    # O atributo inflate de SKN separaria essas cópias segundo normais diferentes
    # e abriria fendas na gola e nas mangas. Aqui a superfície fica contínua.
    normais = np.zeros_like(vp)
    normal_face = np.cross(vp[f[:, 1]] - vp[f[:, 0]], vp[f[:, 2]] - vp[f[:, 0]])
    for canto in range(3):
        np.add.at(normais, f[:, canto], normal_face)
    normais /= np.maximum(np.linalg.norm(normais, axis=1, keepdims=True), 1e-12)
    vp += 0.008 * normais
    guardar_skin("roupa_realista", vp, u, f, t, wp, dados)

    # Cabelo rígido relativamente à cabeça; não estica com os ombros.
    v, u, f, t = ler_obj(cabelo.with_suffix(".obj"))
    v = ajustar_proxy(cabelo.with_suffix(".mhclo"), base, v)
    vh = v @ faceM.T + faceT
    guardar_skin(
        "cabelo_realista", vh, u, f, t, {"cabeca_body": np.ones(len(v))}, dados
    )

    # O sapato direito é contínuo: a biqueira flete com o antepé, sem um corte.
    # A malha mantém sola, atacadores e textura originais do recurso CC0.
    v, u, f, t = ler_obj(sapato.with_suffix(".obj"))
    v = ajustar_proxy(sapato.with_suffix(".mhclo"), base, v)
    vs = np.zeros_like(v)
    ws = {
        n: np.zeros(len(v))
        for n in ["pe_esq", "pe_dir", "antepe_dir", "canela_esq", "canela_dir"]
    }
    for s, sign in [("esq", 1), ("dir", -1)]:
        sel = sign * v[:, 1] > 0
        foot = ponto("foot." + ("L" if s == "esq" else "R"))
        local = v[sel] - foot
        # Mesmo comprimento e largura úteis dos colisores: 28 x 12 cm.
        local[:, 0] = (
            -0.095 + (local[:, 0] - local[:, 0].min()) / np.ptp(local[:, 0]) * 0.28
        )
        local[:, 1] -= (local[:, 1].max() + local[:, 1].min()) / 2
        local[:, 1] *= 0.115 / np.ptp(local[:, 1])
        local[:, 2] = -0.090 + (local[:, 2] - local[:, 2].min()) * 0.95
        vs[sel] = local + dados.body("pe_" + s).xpos
        toe = np.clip((local[:, 0] - 0.095) / 0.065, 0, 1)
        toe = toe * toe * (3 - 2 * toe)
        # A meia acompanha gradualmente a canela acima do tornozelo.
        # Prendê-la toda ao pé faria o seu bordo afastar-se da perna ao rodar.
        meia = np.clip((local[:, 2] - 0.005) / 0.055, 0, 1)
        meia = meia * meia * (3 - 2 * meia)
        ws["canela_" + s][sel] = meia
        ws["pe_" + s][sel] = (1 - meia) * (1 - toe if s == "dir" else 1)
        if s == "dir":
            ws["antepe_dir"][sel] = (1 - meia) * toe
    guardar_skin("sapatos_realistas", vs, u, f, t, ws, dados)

    # Alterar apenas elementos visuais. O parser conserva os comentários do XML.
    tree = ET.parse(
        P / "golfista.xml",
        parser=ET.XMLParser(target=ET.TreeBuilder(insert_comments=True)),
    )
    root = tree.getroot()
    # A luz difusa mostra o volume sem as faixas de auto-sombra do mapa de
    # sombras de OpenGL sobre peles finas. A opção é exclusivamente visual.
    visual = root.find("visual")
    visual.find("headlight").attrib.update(
        ambient=".35 .35 .35", diffuse=".45 .45 .45", specular=".03 .03 .03"
    )
    quality = visual.find("quality")
    if quality is None:
        quality = ET.SubElement(visual, "quality")
    quality.attrib.update(shadowsize="4096", offsamples="4")
    lights = root.findall("worldbody/light")
    lights[0].attrib.clear()
    lights[0].attrib.update(
        name="sol",
        type="directional",
        pos="0 0 5",
        dir="0 0 -1",
        diffuse=".5 .5 .5",
        specular=".05 .05 .05",
        castshadow="false",
    )
    lights[1].attrib.clear()
    lights[1].attrib.update(
        name="preenchimento",
        pos="-2 2 3",
        diffuse=".2 .2 .2",
        specular="0 0 0",
        castshadow="false",
    )
    root.find(".//geom[@name='mao_visual_dir']").set("rgba", ".80 .56 .42 1")
    for tag in ["asset", "deformable"]:
        old = root.find(tag)
        if old is not None:
            root.remove(old)
    for body in root.findall(".//body"):
        for geom in list(body.findall("geom")):
            if geom.get("name", "").startswith("visual_sapato"):
                body.remove(geom)
    asset = ET.SubElement(root, "asset")
    asset.append(
        ET.Comment(
            " Recursos visuais CC0; materiais não alteram massas, atrito ou motores. "
        )
    )
    for nome, ficheiro in [
        ("pele_foto", "skins/young_caucasian_male/young_lightskinned_male_diffuse.png"),
        ("roupa_foto", "clothes/male_casualsuit06/male_casualsuit06_diffuse.png"),
        ("sapato_foto", "clothes/shoes05/shoes05_diffuse.png"),
        ("cabelo_foto", "hair/short04/short04_diffuse.png"),
    ]:
        path = FONTES / ficheiro
        if not path.exists():
            raise FileNotFoundError(path)
        ET.SubElement(
            asset, "texture", name=nome, type="2d", file=str(path.relative_to(P))
        )
        ET.SubElement(
            asset, "material", name=nome, texture=nome, specular=".08", shininess=".12"
        )
    for s in ["esq", "dir"]:
        ET.SubElement(
            asset, "mesh", name="mao_visual_" + s, file="assets/mao_" + s + ".obj"
        )
    ET.SubElement(
        asset,
        "texture",
        name="ceu",
        type="skybox",
        builtin="gradient",
        rgb1=".45 .65 .82",
        rgb2=".82 .89 .94",
        width="512",
        height="3072",
    )
    deform = ET.SubElement(root, "deformable")
    deform.append(
        ET.Comment(
            " SKN contém a malha, as coordenadas UV e os pesos ligados aos corpos físicos. "
        )
    )
    for n, mat in [
        ("pele_realista", "pele_foto"),
        ("roupa_realista", "roupa_foto"),
        ("sapatos_realistas", "sapato_foto"),
        ("cabelo_realista", "cabelo_foto"),
    ]:
        ET.SubElement(
            deform,
            "skin",
            name=n,
            file="assets/" + n + ".skn",
            material=mat,
            group="0",
            inflate="0",
        )
    ET.indent(tree)
    tree.write(P / "golfista.xml", encoding="utf-8", xml_declaration=True)
    print("Aparência reconstruída; a dinâmica e o controlador não foram modificados.")


if __name__ == "__main__":
    main()
